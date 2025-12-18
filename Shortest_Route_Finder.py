import sys
import os
import json
import time
import heapq
import requests
import subprocess
from collections import deque

# Handle Linux Wayland/Gnome scaling/flicker issues
os.environ["QT_QPA_PLATFORM"] = "xcb"

try:
    import networkx as nx
    import sumolib
    import pyproj  # Required for coordinate transformation
    from PyQt5.QtWidgets import *
    from PyQt5.QtCore import *
    from PyQt5.QtWebEngineWidgets import *
    from PyQt5.QtWebChannel import QWebChannel
    from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
    from matplotlib.figure import Figure
except ImportError as e:
    print(f"Missing library: {e}. Run: pip install PyQt5 PyQtWebEngine requests sumolib networkx matplotlib pyproj")
    sys.exit(1)

# --- Manual Algorithm Implementations ---

def manual_bfs(graph, start, goal):
    queue = deque([[start]])
    visited = {start}
    count = 0
    while queue:
        path = queue.popleft()
        node = path[-1]
        count += 1
        if node == goal: return path, count
        for n in graph.neighbors(node):
            if n not in visited:
                visited.add(n)
                queue.append(path + [n])
    return None, count

def manual_ucs(graph, start, goal):
    queue = [(0, start, [])]
    visited = {}
    count = 0
    while queue:
        (cost, node, path) = heapq.heappop(queue)
        count += 1
        if node not in visited or cost < visited[node]:
            visited[node] = cost
            new_path = path + [node]
            if node == goal: return new_path, count
            for n in graph.neighbors(node):
                w = graph[node][n].get('weight', 1)
                heapq.heappush(queue, (cost + w, n, new_path))
    return None, count

def manual_astar(graph, start, goal, net):
    def h(node_id):
        try:
            n1 = net.getNode(node_id).getCoord()
            n2 = net.getNode(goal).getCoord()
            return ((n1[0]-n2[0])**2 + (n1[1]-n2[1])**2)**0.5 / 13.8
        except: return 0

    queue = [(0 + h(start), 0, start, [])]
    visited = {}
    count = 0
    while queue:
        (f, g, node, path) = heapq.heappop(queue)
        count += 1
        if node not in visited or g < visited[node]:
            visited[node] = g
            new_path = path + [node]
            if node == goal: return new_path, count
            for n in graph.neighbors(node):
                new_g = g + graph[node][n].get('weight', 1)
                heapq.heappush(queue, (new_g + h(n), new_g, n, new_path))
    return None, count

# --- Leaflet Map HTML ---

MAP_HTML = """
<!DOCTYPE html>
<html>
<head>
    <link rel="stylesheet" href="https://unpkg.com/leaflet@1.7.1/dist/leaflet.css" />
    <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/leaflet.draw/1.0.4/leaflet.draw.css"/>
    <script src="https://unpkg.com/leaflet@1.7.1/dist/leaflet.js"></script>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/leaflet.draw/1.0.4/leaflet.draw.js"></script>
    <style>#map { height: 100vh; width: 100%; }</style>
</head>
<body>
    <div id="map"></div>
    <script>
        var map = L.map('map').setView([35.6892, 51.3890], 13);
        L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png').addTo(map);

        var drawnItems = new L.FeatureGroup();
        map.addLayer(drawnItems);
        var drawControl = new L.Control.Draw({
            draw: { polygon: false, circle: false, circlemarker: false, polyline: false, marker: true, rectangle: true }
        });
        map.addControl(drawControl);

        var points = [];
        var boundingBox = null;

        map.on(L.Draw.Event.CREATED, function (e) {
            if (e.layerType === 'rectangle') {
                if (boundingBox) drawnItems.removeLayer(boundingBox);
                boundingBox = e.layer;
                drawnItems.addLayer(e.layer);
            } else if (e.layerType === 'marker') {
                if (points.length >= 2) {
                    points.forEach(p => drawnItems.removeLayer(p));
                    points = [];
                }
                points.push(e.layer);
                drawnItems.addLayer(e.layer);
            }
        });

        function getMapData() {
            if (!boundingBox) return { error: "Draw a rectangle first." };
            if (points.length < 2) return { error: "Place Start and End markers." };
            var b = boundingBox.getBounds();
            return {
                bbox: { west: b.getWest(), south: b.getSouth(), east: b.getEast(), north: b.getNorth() },
                points: points.map(p => [p.getLatLng().lat, p.getLatLng().lng])
            };
        }

        window.drawPaths = function(paths) {
            var colors = {'BFS': 'blue', 'UCS': 'green', 'A*': 'red'};
            for (var algo in paths) {
                L.polyline(paths[algo], {color: colors[algo], weight: (algo=='A*'?5:2), opacity: 0.6}).addTo(map);
            }
        };
    </script>
</body>
</html>
"""

# --- Worker Thread ---

class MapWorker(QThread):
    finished = pyqtSignal(dict)
    log = pyqtSignal(str)
    error = pyqtSignal(str)

    def __init__(self, data):
        super().__init__()
        self.data = data

    def run(self):
        bbox = self.data['bbox']
        osm_file = "map.osm"
        net_file = "map.net.xml"

        try:
            # 1. Download OSM
            self.log.emit("Downloading road network...")
            query = f"""[out:xml][timeout:30];(way({bbox['south']},{bbox['west']},{bbox['north']},{bbox['east']})["highway"];>;);out body;"""
            r = requests.post("https://overpass-api.de/api/interpreter", data={'data': query})
            if "osm" not in r.text[:100]:
                self.error.emit("Failed to get OSM data. Check internet or selection size.")
                return
            with open(osm_file, "w") as f: f.write(r.text)

            # 2. Convert to SUMO
            self.log.emit("Building SUMO network...")
            subprocess.run(["netconvert", "--osm-files", osm_file, "-o", net_file, "--geometry.remove", "true", "--junctions.join", "true"], capture_output=True)

            # 3. Analyze Graph
            self.log.emit("Analyzing roads and edges...")
            net = sumolib.net.readNet(net_file)
            G = nx.DiGraph()
            for edge in net.getEdges():
                G.add_edge(edge.getFromNode().getID(), edge.getToNode().getID(), 
                           weight=edge.getLength()/max(edge.getSpeed(), 0.1), length=edge.getLength())

            # 4. Snap Clicks to Nearest Edges
            pts = self.data['points']
            s_node = self.get_nearest_edge_node(net, pts[0])
            e_node = self.get_nearest_edge_node(net, pts[1])

            self.log.emit(f"Routing from nearest edge node: {s_node} to {e_node}")

            results = {
                'BFS': manual_bfs(G, s_node, e_node),
                'UCS': manual_ucs(G, s_node, e_node),
                'A*': manual_astar(G, s_node, e_node, net)
            }

            output = {}
            for algo, (path, count) in results.items():
                if not path: continue
                coords = []
                dist = 0
                for i in range(len(path)):
                    lon, lat = net.convertXY2LonLat(*net.getNode(path[i]).getCoord())
                    coords.append([lat, lon])
                    if i < len(path)-1: dist += G[path[i]][path[i+1]]['length']
                output[algo] = {"coords": coords, "count": count, "dist": dist}

            if not output:
                self.error.emit("No route possible between these road segments.")
            else:
                self.finished.emit(output)

        except Exception as e:
            self.error.emit(f"Error: {str(e)}")

    def get_nearest_edge_node(self, net, pt):
        # pt is [lat, lon]
        x, y = net.convertLonLat2XY(pt[1], pt[0])
        # Find edges within 150m of the click
        nearby = net.getNeighboringEdges(x, y, 150)
        if not nearby:
            # Ultimate fallback to nearest raw node
            return min(net.getNodes(), key=lambda n: (n.getCoord()[0]-x)**2 + (n.getCoord()[1]-y)**2).getID()
        
        # Sort by distance (nearby is list of (edge, distance))
        nearby.sort(key=lambda x: x[1])
        closest_edge = nearby[0][0]
        return closest_edge.getToNode().getID()

# --- GUI ---

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Edge-Snapping AI Route Finder")
        self.resize(1100, 850)

        main = QWidget()
        self.setCentralWidget(main)
        layout = QVBoxLayout(main)

        self.go_btn = QPushButton("Calculate Shortest Route (Snapping to Roads)")
        self.go_btn.setStyleSheet("height: 40px; font-weight: bold; background: #2c3e50; color: white;")
        self.go_btn.clicked.connect(self.run_logic)
        layout.addWidget(self.go_btn)

        self.tabs = QTabWidget()
        self.map = QWebEngineView()
        self.map.setHtml(MAP_HTML)
        self.log = QTextEdit(readOnly=True)
        self.log.setStyleSheet("background: #1a1a1a; color: #00ff00;")
        self.chart = FigureCanvas(Figure(figsize=(8, 6)))

        self.tabs.addTab(self.map, "Map View")
        self.tabs.addTab(self.log, "Process Logs")
        self.tabs.addTab(self.chart, "Performance Comparison")
        layout.addWidget(self.tabs)

    def run_logic(self):
        self.map.page().runJavaScript("getMapData()", self.start_worker)

    def start_worker(self, data):
        if not data or "error" in data:
            QMessageBox.warning(self, "Warning", data.get("error", "Invalid input"))
            return
        self.log.clear()
        self.tabs.setCurrentIndex(1)
        self.go_btn.setEnabled(False)
        self.worker = MapWorker(data)
        self.worker.log.connect(self.log.append)
        self.worker.error.connect(self.on_error)
        self.worker.finished.connect(self.on_finish)
        self.worker.start()

    def on_error(self, msg):
        self.go_btn.setEnabled(True)
        QMessageBox.critical(self, "Error", msg)
        self.tabs.setCurrentIndex(0)

    def on_finish(self, res):
        self.go_btn.setEnabled(True)
        # Draw on map
        paths = {k: v['coords'] for k, v in res.items()}
        self.map.page().runJavaScript(f"drawPaths({json.dumps(paths)})")
        
        # Update Chart
        self.chart.figure.clear()
        ax1, ax2 = self.chart.figure.subplots(2, 1)
        names = list(res.keys())
        counts = [res[n]['count'] for n in names]
        dists = [res[n]['dist'] for n in names]
        
        ax1.bar(names, counts, color=['#3498db', '#2ecc71', '#e74c3c'])
        ax1.set_title("Algorithm Efficiency (Nodes Expanded)")
        ax2.bar(names, dists, color=['#3498db', '#2ecc71', '#e74c3c'])
        ax2.set_title("Total Travel Distance (m)")
        
        self.chart.figure.tight_layout()
        self.chart.draw()
        self.tabs.setCurrentIndex(0)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())