<div align="center">
  <img src="https://img.shields.io/badge/Python-3.8+-blue.svg" alt="Python Version">
  <img src="https://img.shields.io/badge/Framework-PyQt5-green.svg" alt="Framework">
  <img src="https://img.shields.io/badge/Engine-SUMO-orange.svg" alt="SUMO Engine">
  <img src="https://img.shields.io/badge/Interface-Leaflet.js-red.svg" alt="Leaflet">
</div>

---

## 📖 Overview
**AI Route Finder Pro** is a desktop application designed to visualize how Artificial Intelligence solves real-world navigation problems. It pulls live data from **OpenStreetMap**, converts it into a mathematical graph using **SUMO**, and runs competitive pathfinding simulations.



## 🚀 Installation & Setup

### 1. External Requirements
This project relies on the **SUMO (Simulation of Urban MObility)** suite for road network processing.
* **Windows:** [Download SUMO](https://sumo.dlr.de/docs/Downloads.php). Add the `bin` folder to your **System Environment Variables**.
* **Linux:** Run `sudo apt-get install sumo sumo-tools`.

### 2. Python Libraries
Install the necessary dependencies via pip:
```bash
pip install PyQt5 PyQtWebEngine requests sumolib networkx matplotlib reportlab
3. Run the AppBashpython main.py
🛠️ Feature BreakdownInteractive Selection: Draw a rectangle on the map to define your search area.Smart Snapping: Markers automatically snap to the nearest valid road junction.Search Cloud (Exploration): Use the "Show Explored Nodes" button to see the "mental map" of the AI as it searches.Live Metrics: Real-time progress bar for Map Downloads -> Net Conversion -> Algorithm Solving.PDF Export: Generates a professional report with path statistics and comparison charts.🧠 Supported AlgorithmsAlgorithmLogic TypeEfficiencyBest Use CaseBFSUninformedLow (Brute Force)Finding the path with the fewest turns.UCSCost-BasedMediumFinding the guaranteed fastest time.*A-Star (A)**Informed (Heuristic)High (Optimal)Fastest route with minimum CPU usage.📄 How to UseDraw a Box: Use the rectangle tool to select your map area.Set Points: Place two markers (Start and Finish).Calculate: Hit the calculate button and watch the progress bar.Compare: Toggle the explored nodes button to compare the search area of BFS vs A*.Report: Click "Save PDF Report" to export your results.⚙️ Technical StackFrontend: PyQt5 & Leaflet.js (JavaScript)Backend: Python 3Graph Processing: NetworkXNetwork Engine: SUMO netconvertData Source: Overpass API (OpenStreetMap)
