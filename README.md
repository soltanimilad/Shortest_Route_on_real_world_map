Shortest Path finder and Algorithms Benchmark

An interactive desktop application for comparing classical and heuristic search algorithms on real-world road networks using OpenStreetMap, SUMO, and PyQt5.

The tool allows users to visually explore how different algorithms behave in terms of time, distance, and nodes expanded, with animated routes, layer control, benchmark charts, and PDF reporting.

✨ Features
🧭 Supported Algorithms

BFS (Breadth-First Search)

UCS (Uniform Cost Search)

A* with multiple heuristics:

A*(Zero)

A*(Euclidean)

A*(Manhattan)

A*(OptimisticTime)

🗺️ Interactive Map

OpenStreetMap tiles (Leaflet)

Draw bounding box to limit data download

Place start & end markers

Animated routes following true road geometry

Toggle routes on/off using layer control

Exploration visualization (visited nodes)

📊 Benchmarking & Analysis

Execution time (log scale)

Nodes expanded

Total route distance

Color-consistent bars per algorithm

Side-by-side comparison charts

📋 Results Table

Algorithm name

Time taken (seconds)

Nodes expanded

Distance (meters)

📄 PDF Report Export

Benchmark charts

Summary table

One-click export to AI_Project_Report.pdf

🎨 Color Coding (Consistent Everywhere)
Algorithm	Color
BFS	Blue
UCS	Green
A*(Zero)	Red
A*(Euclidean)	Black
A*(Manhattan)	Purple
A*(OptimisticTime)	Orange
🧠 Why This Project Is Interesting

Uses real road networks, not grid worlds

Separates search topology from visual geometry

Demonstrates heuristic admissibility effects

Makes performance differences visually obvious

Suitable for:

AI courses

Search algorithm analysis

Research demos

🛠️ Installation
1️⃣ System Requirements

Python 3.9+

Linux / macOS / Windows

Internet connection (for OpenStreetMap)

2️⃣ Install SUMO

SUMO is required for road network processing.

Ubuntu / Debian

sudo apt install sumo sumo-tools


macOS (Homebrew)

brew install sumo


Windows
Download from: https://www.eclipse.org/sumo/

Make sure netconvert is in your PATH:

netconvert --version

3️⃣ Python Dependencies

Create and activate a virtual environment:

python3 -m venv .venv
source .venv/bin/activate


Install required packages:

pip install \
  PyQt5 \
  PyQtWebEngine \
  networkx \
  requests \
  matplotlib \
  reportlab \
  sumolib

▶️ Running the Application
python Shortest_Route_Finder.py

🧪 How to Use

Draw a rectangle on the map (defines OSM download area)

Place two markers

First = Start

Second = Goal

Click “Calculate All Routes”

Switch tabs to explore:

🗺️ Map View (animated routes)

📋 Statistics table

📊 Benchmark charts

📝 Console logs

Click “Export PDF Report” to save results

📁 Project Structure
AI_Project/
│
├── Shortest_Route_Finder.py   # Main application
├── README.md                 # This file
├── .venv/                    # Virtual environment (optional)
└── AI_Project_Report.pdf     # Generated report

🧩 Technical Highlights

Uses Overpass API for live OpenStreetMap data

Converts OSM → SUMO network with preserved geometry

Search runs on graph topology

Visualization uses edge shapes for realism

Qt worker threads prevent UI freezing

Leaflet embedded via QWebEngineView

⚠️ Notes & Limitations

Large bounding boxes may increase download time

Overpass API rate limits may apply

Designed for educational & experimental use
