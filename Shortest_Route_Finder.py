import sys, os, json, heapq, requests, subprocess, time
from collections import deque

# Handle Linux/Wayland issues
if sys.platform.startswith('linux'):
    os.environ["QT_QPA_PLATFORM"] = "xcb"

try:
    import networkx as nx
    import sumolib
    from PyQt5.QtWidgets import *
    from PyQt5.QtCore import *
    from PyQt5.QtGui import QColor
    from PyQt5.QtWebEngineWidgets import *
    from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
    from matplotlib.figure import Figure
    from reportlab.pdfgen import canvas
    from reportlab.lib.pagesizes import letter
except ImportError as e:
    print(f"Missing library: {e}")
    sys.exit(1)

# --- Heuristics ---
def h_zero(u, v, net): return 0
def h_euclidean(u, v, net):
    n1, n2 = net.getNode(u).getCoord(), net.getNode(v).getCoord()
    return ((n1[0]-n2[0])**2 + (n1[1]-n2[1])**2)**0.5
def h_manhattan(u, v, net):
    n1, n2 = net.getNode(u).getCoord(), net.getNode(v).getCoord()
    return abs(n1[0]-n2[0]) + abs(n1[1]-n2[1])
def h_optimistic_time(u, v, net):
    return h_euclidean(u, v, net) / 33.3

# --- Algorithms ---
def run_bfs(graph, start, goal):
    if start not in graph: return None, 0, [], 0
    t0 = time.time(); queue = deque([[start]]); visited = {start}; explored = []
    while queue:
        path = queue.popleft(); node = path[-1]; explored.append(node)
        if node == goal: return path, len(explored), explored, time.time()-t0
        for n in graph.neighbors(node):
            if n not in visited: visited.add(n); queue.append(path + [n])
    return None, 0, [], 0

def run_ucs(graph, start, goal):
    if start not in graph: return None, 0, [], 0
    t0 = time.time(); queue = [(0, start, [])]; visited = {}; explored = []
    while queue:
        (cost, node, path) = heapq.heappop(queue)
        if node in visited and visited[node] <= cost: continue
        visited[node] = cost; explored.append(node); new_path = path + [node]
        if node == goal: return new_path, len(explored), explored, time.time()-t0
        for n in graph.neighbors(node):
            w = graph[node][n].get('weight', 1)
            heapq.heappush(queue, (cost + w, n, new_path))
    return None, 0, [], 0

def run_astar(graph, start, goal, net, h_func):
    if start not in graph: return None, 0, [], 0
    t0 = time.time(); queue = [(h_func(start, goal, net), 0, start, [])]; visited = {}; explored = []
    while queue:
        (f, g, node, path) = heapq.heappop(queue)
        if node in visited and visited[node] <= g: continue
        visited[node] = g; explored.append(node); new_path = path + [node]
        if node == goal: return new_path, len(explored), explored, time.time()-t0
        for n in graph.neighbors(node):
            new_g = g + graph[node][n].get('weight', 1)
            heapq.heappush(queue, (new_g + h_func(n, goal, net), new_g, n, new_path))
    return None, 0, [], 0

# --- HTML Map ---
MAP_HTML = """
<!DOCTYPE html>
<html>
<head>
    <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
    <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/leaflet.draw/1.0.4/leaflet.draw.css"/>
    <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/leaflet.draw/1.0.4/leaflet.draw.js"></script>
    <style> 
        body, html, #map { height: 100%; margin: 0; background: #eee; } 
        .path-anim { stroke-dasharray: 15, 20; animation: dash 2.5s linear infinite; } 
        @keyframes dash { to { stroke-dashoffset: -100; } } 
    </style>
</head>
<body>
    <div id="map"></div>
    <script>
        var map = L.map('map').setView([35.6892, 51.3890], 13);
        L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png').addTo(map);
        var drawnItems = new L.FeatureGroup().addTo(map);
        var pathGroup = L.layerGroup().addTo(map);
        var exploredGroup = L.layerGroup().addTo(map);
        var connectionLine = L.polyline([], {color: '#333', weight: 3, dashArray: '12, 12', opacity: 0.7}).addTo(map);
        var layerControl = L.control.layers(null, {"Exploration": exploredGroup}, {collapsed: false}).addTo(map);

        new L.Control.Draw({draw: {polygon:false, circle:false, circlemarker:false, polyline:false, marker:true, rectangle:true}}).addTo(map);

        var points = [], boundingBox = null;
        map.on(L.Draw.Event.CREATED, function (e) {
            if (e.layerType === 'rectangle') { 
                if (boundingBox) drawnItems.removeLayer(boundingBox); 
                boundingBox = e.layer; drawnItems.addLayer(e.layer); 
            }
            else if (e.layerType === 'marker') { 
                if (points.length >= 2) { 
                    points.forEach(p => drawnItems.removeLayer(p)); 
                    points = []; connectionLine.setLatLngs([]); 
                    pathGroup.clearLayers(); exploredGroup.clearLayers();
                }
                points.push(e.layer); drawnItems.addLayer(e.layer); 
                if (points.length === 2) { connectionLine.setLatLngs([points[0].getLatLng(), points[1].getLatLng()]); }
            }
        });

        function getMapData() {
            if (!boundingBox || points.length < 2) return { error: "Draw box and place 2 markers." };
            return { bbox: { west: boundingBox.getBounds().getWest(), south: boundingBox.getBounds().getSouth(), east: boundingBox.getBounds().getEast(), north: boundingBox.getBounds().getNorth() }, points: points.map(p => [p.getLatLng().lat, p.getLatLng().lng]) };
        }

        window.drawResults = function(dataStr) {
            var data = JSON.parse(dataStr); pathGroup.clearLayers(); exploredGroup.clearLayers();
            var colors = {'BFS': '#007bff', 'UCS': '#28a745', 'A*(Zero)': '#dc3545', 'A*(Euclidean)': '#343a40', 'A*(Manhattan)': '#6f42c1', 'A*(OptimisticTime)': '#fd7e14'};
            Object.keys(data).forEach(algo => {
                var info = data[algo];
                var poly = L.polyline(info.full_geometry, {color: colors[algo], weight: 8, opacity: 0.95, className: 'path-anim'}).addTo(pathGroup);
                layerControl.addOverlay(poly, algo);
                info.explored.forEach(c => L.circleMarker(c, {radius: 2.5, color: colors[algo], opacity: 0.6, fillOpacity: 0.6}).addTo(exploredGroup));
            });
            if (Object.keys(data).length > 0) map.fitBounds(pathGroup.getBounds());
        };
    </script>
</body>
</html>
"""

class MapWorker(QThread):
    finished = pyqtSignal(dict); log = pyqtSignal(str, str)
    def __init__(self, data): super().__init__(); self.data = data
    
    def cleanup_files(self, files):
        for f in files:
            if os.path.exists(f): 
                os.remove(f)
                self.log.emit(f"🗑️ File cleaned: {os.path.basename(f)}", "gray")

    def run(self):
        osm = os.path.abspath("map.osm")
        net_f = os.path.abspath("map.net.xml")
        try:
            self.log.emit("🌐 Downloading OSM data from Overpass...", "white")
            bbox = self.data['bbox']
            q = f"""[out:xml][timeout:30];(way({bbox['south']},{bbox['west']},{bbox['north']},{bbox['east']})["highway"];>;);out body;"""
            r = requests.post("https://overpass-api.de/api/interpreter", data={'data': q})
            with open(osm, "w") as f: f.write(r.text)
            
            self.log.emit("🛠️ Converting to SUMO Network (preserving geometry)...", "white")
            subprocess.run(["netconvert", "--osm-files", osm, "-o", net_f, "--geometry.remove", "false", "--junctions.join", "true"], capture_output=True)
            
            # Load the network
            net = sumolib.net.readNet(net_f)
            
            G = nx.DiGraph()
            edge_shapes = {}
            for e in net.getEdges():
                u, v = e.getFromNode().getID(), e.getToNode().getID()
                G.add_edge(u, v, weight=e.getLength()/max(e.getSpeed(), 0.1), length=e.getLength())
                raw_shape = e.getShape()
                edge_shapes[(u, v)] = [list(net.convertXY2LonLat(p[0], p[1]))[::-1] for p in raw_shape]
            
            # Run cleanup after loading memory
            self.cleanup_files([osm, net_f])

            def snap(pt):
                x, y = net.convertLonLat2XY(pt[1], pt[0])
                nb = net.getNeighboringEdges(x, y, 300)
                return sorted(nb, key=lambda i: i[1])[0][0].getToNode().getID() if nb else net.getNodes()[0].getID()
            
            s_n, e_n = snap(self.data['points'][0]), snap(self.data['points'][1])
            self.log.emit("🚀 Running AI search algorithms...", "cyan")
            
            algos = {
                'BFS': lambda: run_bfs(G, s_n, e_n), 
                'UCS': lambda: run_ucs(G, s_n, e_n), 
                'A*(Zero)': lambda: run_astar(G, s_n, e_n, net, h_zero), 
                'A*(Euclidean)': lambda: run_astar(G, s_n, e_n, net, h_euclidean), 
                'A*(Manhattan)': lambda: run_astar(G, s_n, e_n, net, h_manhattan), 
                'A*(OptimisticTime)': lambda: run_astar(G, s_n, e_n, net, h_optimistic_time)
            }
            
            final_res = {}
            for name, func in algos.items():
                path, count, explored, dur = func()
                if path:
                    full_geo = []
                    for i in range(len(path)-1):
                        u, v = path[i], path[i+1]
                        if (u, v) in edge_shapes: full_geo.extend(edge_shapes[(u, v)])
                    
                    final_res[name] = {
                        "full_geometry": full_geo,
                        "explored": [list(net.convertXY2LonLat(*net.getNode(n).getCoord()))[::-1] for n in explored[::5]],
                        "count": count,
                        "dist": sum(G[path[i]][path[i+1]]['length'] for i in range(len(path)-1)),
                        "time": dur
                    }
            
            self.log.emit("🚀 PROCESS COMPLETE: All routes calculated and files cleaned!", "#00ff00")
            self.finished.emit(final_res)
        except Exception as e: 
            self.log.emit(f"❌ Error: {str(e)}", "red")
            self.cleanup_files([osm, net_f])

class App(QMainWindow):
    def __init__(self):
        super().__init__(); self.setWindowTitle("AI Route Finder Pro (Full Fix)"); self.resize(1200, 900); self.stats = None
        main = QWidget(); self.setCentralWidget(main); layout = QVBoxLayout(main)
        
        btns = QHBoxLayout()
        self.run_btn = QPushButton("Calculate All Routes"); self.run_btn.clicked.connect(self.start)
        self.pdf_btn = QPushButton("Export PDF Report"); self.pdf_btn.clicked.connect(self.make_pdf)
        btns.addWidget(self.run_btn); btns.addWidget(self.pdf_btn); layout.addLayout(btns)
        
        self.tabs = QTabWidget()
        self.map_view = QWebEngineView(); self.map_view.setHtml(MAP_HTML)
        self.table = QTableWidget(0, 4); self.table.setHorizontalHeaderLabels(["Algorithm", "Time (s)", "Expanded", "Distance (m)"])
        self.chart = FigureCanvas(Figure(figsize=(8,8))); self.log_box = QTextEdit(readOnly=True)
        self.log_box.setStyleSheet("background:#121212; color: #d4d4d4; font-family: 'Consolas', monospace;")
        
        self.tabs.addTab(self.map_view, "Map View"); self.tabs.addTab(self.table, "Statistics"); self.tabs.addTab(self.chart, "Benchmarks"); self.tabs.addTab(self.log_box, "Console Logs")
        layout.addWidget(self.tabs)

    def append_log(self, txt, color): 
        self.log_box.append(f"<span style='color:{color}'>{txt}</span>")

    def start(self): 
        self.map_view.page().runJavaScript("getMapData()", self.run_worker)

    def run_worker(self, data):
        if not data or "error" in data: 
            self.append_log("⚠️ Error: Area or points not selected.", "yellow")
            return
        self.worker = MapWorker(data)
        self.worker.log.connect(self.append_log)
        self.worker.finished.connect(self.update_ui)
        self.worker.start()

    def update_ui(self, results):
        if not results: return
        self.stats = results
        self.map_view.page().runJavaScript(f"drawResults('{json.dumps(results)}')")
        self.table.setRowCount(0)
        colors = {'BFS':'#007bff','UCS':'#28a745','A*(Zero)':'#dc3545','A*(Euclidean)':'#343a40','A*(Manhattan)':'#6f42c1','A*(OptimisticTime)':'#fd7e14'}
        for i, (name, d) in enumerate(results.items()):
            self.table.insertRow(i)
            self.table.setItem(i, 0, QTableWidgetItem(name))
            self.table.setItem(i, 1, QTableWidgetItem(f"{d['time']:.4f}"))
            self.table.setItem(i, 2, QTableWidgetItem(str(d['count'])))
            self.table.setItem(i, 3, QTableWidgetItem(f"{d['dist']:.1f}"))
        
        self.chart.figure.clear()
        ax = self.chart.figure.subplots(2, 1)
        names = list(results.keys())
        ax[0].bar(names, [d['time'] for d in results.values()], color=[colors.get(n) for n in names])
        ax[0].set_yscale('log'); ax[0].set_title("Execution Time (Log)")
        ax[1].bar(names, [d['count'] for d in results.values()], color=[colors.get(n) for n in names])
        ax[1].set_title("Nodes Expanded")
        self.chart.figure.tight_layout()
        self.chart.draw()

    def make_pdf(self):
        if not self.stats: return
        self.chart.figure.savefig("chart_tmp.png")
        c = canvas.Canvas("AI_Project_Report.pdf", pagesize=letter); c.setFont("Helvetica-Bold", 16)
        c.drawString(50, 750, "AI Routing Benchmark Report"); c.drawImage("chart_tmp.png", 50, 400, width=500, height=300)
        y = 380
        for name, d in self.stats.items():
            c.setFont("Helvetica", 10); c.drawString(50, y, f"{name}: {d['time']:.4f}s | {d['count']} nodes | {d['dist']:.1f}m"); y -= 15
        c.save()
        os.remove("chart_tmp.png")
        QMessageBox.information(self, "Success", "Report saved as AI_Project_Report.pdf")

if __name__ == "__main__":
    app = QApplication(sys.argv); w = App(); w.show(); sys.exit(app.exec_())