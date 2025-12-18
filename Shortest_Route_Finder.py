import sys, os, json, heapq, requests, subprocess
from collections import deque

# Safety check for Linux users
if sys.platform.startswith('linux'):
    os.environ["QT_QPA_PLATFORM"] = "xcb"

try:
    import networkx as nx
    import sumolib
    import pyproj  
    from PyQt5.QtWidgets import *
    from PyQt5.QtCore import *
    from PyQt5.QtWebEngineWidgets import *
    from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
    from matplotlib.figure import Figure
    # PDF Generation
    from reportlab.pdfgen import canvas
    from reportlab.lib.pagesizes import letter
except ImportError as e:
    print(f"Missing library: {e}")
    sys.exit(1)

# --- Algorithms ---
def manual_bfs(graph, start, goal):
    queue = deque([[start]]); visited = {start}; explored = []
    while queue:
        path = queue.popleft(); node = path[-1]; explored.append(node)
        if node == goal: return path, len(explored), explored
        for n in graph.neighbors(node):
            if n not in visited: visited.add(n); queue.append(path + [n])
    return None, 0, []

def manual_ucs(graph, start, goal):
    queue = [(0, start, [])]; visited = {}; explored = []
    while queue:
        (cost, node, path) = heapq.heappop(queue)
        if node in visited and visited[node] <= cost: continue
        visited[node] = cost; explored.append(node); new_path = path + [node]
        if node == goal: return new_path, len(explored), explored
        for n in graph.neighbors(node):
            w = graph[node][n].get('weight', 1)
            heapq.heappush(queue, (cost + w, n, new_path))
    return None, 0, []

def manual_astar(graph, start, goal, net):
    def h(node_id):
        try:
            n1 = net.getNode(node_id).getCoord()
            n2 = net.getNode(goal).getCoord()
            return ((n1[0]-n2[0])**2 + (n1[1]-n2[1])**2)**0.5 / 13.8
        except: return 0
    queue = [(h(start), 0, start, [])]; visited = {}; explored = []
    while queue:
        (f, g, node, path) = heapq.heappop(queue)
        if node in visited and visited[node] <= g: continue
        visited[node] = g; explored.append(node); new_path = path + [node]
        if node == goal: return new_path, len(explored), explored
        for n in graph.neighbors(node):
            new_g = g + graph[node][n].get('weight', 1)
            heapq.heappush(queue, (new_g + h(n), new_g, n, new_path))
    return None, 0, []

# --- HTML Map ---
MAP_HTML = """
<!DOCTYPE html>
<html>
<head>
    <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
    <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/leaflet.draw/1.0.4/leaflet.draw.css"/>
    <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/leaflet.draw/1.0.4/leaflet.draw.js"></script>
    <style> body, html, #map { height: 100%; margin: 0; } </style>
</head>
<body>
    <div id="map"></div>
    <script>
        var map = L.map('map').setView([35.6892, 51.3890], 13);
        L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png').addTo(map);
        var drawnItems = new L.FeatureGroup().addTo(map);
        var pathGroup = new L.FeatureGroup().addTo(map);
        var exploredGroup = L.layerGroup();
        L.control.layers(null, {"Paths": pathGroup, "Exploration": exploredGroup}).addTo(map);
        new L.Control.Draw({draw: {polygon:false, circle:false, circlemarker:false, polyline:false, marker:true, rectangle:true}}).addTo(map);

        var points = [], boundingBox = null, animations = [];
        map.on(L.Draw.Event.CREATED, function (e) {
            if (e.layerType === 'rectangle') { if (boundingBox) drawnItems.removeLayer(boundingBox); boundingBox = e.layer; drawnItems.addLayer(e.layer); }
            else if (e.layerType === 'marker') { if (points.length >= 2) { points.forEach(p => drawnItems.removeLayer(p)); points = []; } points.push(e.layer); drawnItems.addLayer(e.layer); }
        });

        function getMapData() {
            if (!boundingBox || points.length < 2) return { error: "Draw box and place 2 markers." };
            return { bbox: { west: boundingBox.getBounds().getWest(), south: boundingBox.getBounds().getSouth(), east: boundingBox.getBounds().getEast(), north: boundingBox.getBounds().getNorth() }, points: points.map(p => [p.getLatLng().lat, p.getLatLng().lng]) };
        }

        window.drawResults = function(dataStr) {
            var data = JSON.parse(dataStr); pathGroup.clearLayers(); exploredGroup.clearLayers(); animations.forEach(clearInterval);
            if(boundingBox) { drawnItems.removeLayer(boundingBox); boundingBox = null; }
            var colors = {'BFS': '#3498db', 'UCS': '#2ecc71', 'A*': '#e74c3c'};
            Object.keys(data).forEach(algo => {
                var info = data[algo];
                var poly = L.polyline(info.coords, {color: colors[algo], weight: 6, dashArray: '10, 15'}).addTo(pathGroup);
                var step = 0; var t = setInterval(() => { poly.setStyle({dashOffset: --step * 2}); }, 50); animations.push(t);
                info.explored.forEach(c => L.circleMarker(c, {radius: 2, color: colors[algo], fillOpacity: 0.3, stroke: false}).addTo(exploredGroup));
            });
            map.fitBounds(pathGroup.getBounds());
        };
    </script>
</body>
</html>
"""

class MapWorker(QThread):
    finished = pyqtSignal(str, dict); log = pyqtSignal(str); progress = pyqtSignal(int)

    def __init__(self, data):
        super().__init__(); self.data = data

    def run(self):
        try:
            self.progress.emit(10); self.log.emit("Downloading map data from OpenStreetMap...")
            bbox, osm, net_f = self.data['bbox'], "map.osm", "map.net.xml"
            q = f"""[out:xml][timeout:30];(way({bbox['south']},{bbox['west']},{bbox['north']},{bbox['east']})["highway"];>;);out body;"""
            r = requests.post("https://overpass-api.de/api/interpreter", data={'data': q})
            with open(osm, "w") as f: f.write(r.text)
            
            self.progress.emit(40); self.log.emit("Running netconvert (building SUMO network)...")
            subprocess.run(["netconvert", "--osm-files", osm, "-o", net_f, "--geometry.remove", "true", "--junctions.join", "true"], capture_output=True)
            
            self.progress.emit(60); self.log.emit("Analyzing graph structure...")
            net = sumolib.net.readNet(net_f); G = nx.DiGraph()
            for e in net.getEdges():
                s = max(e.getSpeed(), 0.1)
                G.add_edge(e.getFromNode().getID(), e.getToNode().getID(), weight=e.getLength()/s, speed=s, length=e.getLength())

            self.progress.emit(75); self.log.emit("Calculating paths (BFS, UCS, A*)...")
            def snap(pt):
                x, y = net.convertLonLat2XY(pt[1], pt[0])
                nb = net.getNeighboringEdges(x, y, 200)
                return sorted(nb, key=lambda i: i[1])[0][0].getToNode().getID() if nb else min(net.getNodes(), key=lambda n: (n.getCoord()[0]-x)**2 + (n.getCoord()[1]-y)**2).getID()

            s_n, e_n = snap(self.data['points'][0]), snap(self.data['points'][1])
            res = {'BFS': manual_bfs(G, s_n, e_n), 'UCS': manual_ucs(G, s_n, e_n), 'A*': manual_astar(G, s_n, e_n, net)}

            map_data, stats = {}, {}
            for algo, (path, count, explored) in res.items():
                if not path: continue
                map_data[algo] = {"coords": [list(net.convertXY2LonLat(*net.getNode(n).getCoord()))[::-1] for n in path], "explored": [list(net.convertXY2LonLat(*net.getNode(n).getCoord()))[::-1] for n in explored[::10]]}
                stats[algo] = {"count": count, "dist": round(sum(G[path[i]][path[i+1]]['length'] for i in range(len(path)-1)), 2)}
            
            self.progress.emit(100)
            for f in [osm, net_f]: 
                if os.path.exists(f): os.remove(f)
            self.finished.emit(json.dumps(map_data), stats)
        except Exception as e: self.log.emit(f"Error: {str(e)}")

class App(QMainWindow):
    def __init__(self):
        super().__init__(); self.setWindowTitle("AI Route Finder & PDF Reporter"); self.resize(1100, 850)
        self.last_stats = None
        main = QWidget(); self.setCentralWidget(main); layout = QVBoxLayout(main)
        
        btn_layout = QHBoxLayout()
        self.calc_btn = QPushButton("Calculate Paths"); self.calc_btn.clicked.connect(self.run_process)
        self.pdf_btn = QPushButton("Save PDF Report"); self.pdf_btn.setEnabled(False); self.pdf_btn.clicked.connect(self.create_pdf)
        btn_layout.addWidget(self.calc_btn); btn_layout.addWidget(self.pdf_btn)
        
        self.pbar = QProgressBar(); self.pbar.hide()
        
        layout.addLayout(btn_layout); layout.addWidget(self.pbar)
        
        self.tabs = QTabWidget(); self.map = QWebEngineView(); self.map.setHtml(MAP_HTML)
        self.chart = FigureCanvas(Figure(figsize=(8,6))); self.log = QTextEdit(readOnly=True); self.log.setMaximumHeight(80)
        self.tabs.addTab(self.map, "Map"); self.tabs.addTab(self.chart, "Compare"); self.tabs.addTab(self.log, "Logs")
        layout.addWidget(self.tabs)

    def run_process(self): self.map.page().runJavaScript("getMapData()", self.start_worker)
    def start_worker(self, data):
        if not data or "error" in data: return
        self.calc_btn.setEnabled(False); self.pdf_btn.setEnabled(False)
        self.pbar.show(); self.pbar.setValue(0)
        self.worker = MapWorker(data)
        self.worker.progress.connect(self.pbar.setValue)
        self.worker.log.connect(self.log.append)
        self.worker.finished.connect(self.display)
        self.worker.start()

    def display(self, m_json, stats):
        self.calc_btn.setEnabled(True); self.pdf_btn.setEnabled(True); self.pbar.hide(); self.last_stats = stats
        self.map.page().runJavaScript(f"drawResults({json.dumps(m_json)})")
        
        self.chart.figure.clear(); ax = self.chart.figure.subplots(2, 1); algos = list(stats.keys())
        ax[0].bar(algos, [stats[a]['count'] for a in algos], color=['#3498db', '#2ecc71', '#e74c3c']); ax[0].set_title("Nodes Explored")
        ax[1].bar(algos, [stats[a]['dist'] for a in algos], color=['#3498db', '#2ecc71', '#e74c3c']); ax[1].set_title("Distance (m)")
        self.chart.figure.tight_layout(); self.chart.draw()
        self.log.append("✅ Calculations Complete. Files Cleaned.")

    def create_pdf(self):
        try:
            filename = "Route_Analysis_Report.pdf"
            self.chart.figure.savefig("temp_chart.png")
            c = canvas.Canvas(filename, pagesize=letter)
            c.setFont("Helvetica-Bold", 18); c.drawString(50, 750, "AI Route Analysis Report")
            c.setFont("Helvetica", 10); c.drawString(50, 735, "Performance comparison for graph traversal algorithms")
            c.drawImage("temp_chart.png", 50, 360, width=500, height=350)
            y = 330
            c.setFont("Helvetica-Bold", 12); c.drawString(50, y, "Results Summary:")
            c.setFont("Helvetica", 11)
            for algo, data in self.last_stats.items():
                y -= 20
                c.drawString(60, y, f"• {algo}: {data['count']} nodes explored | Final Distance: {data['dist']}m")
            c.save()
            if os.path.exists("temp_chart.png"): os.remove("temp_chart.png")
            self.log.append(f"📄 Report saved to: {os.path.abspath(filename)}")
            QMessageBox.information(self, "Success", f"Report saved as {filename}")
        except Exception as e: QMessageBox.critical(self, "Error", f"Could not create PDF: {e}")

if __name__ == "__main__":
    q = QApplication(sys.argv); w = App(); w.show(); sys.exit(q.exec_())