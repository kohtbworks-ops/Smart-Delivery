#!/usr/bin/env python3
"""
SmartDelivery Flask Server
Runs the C++ backend binary and serves results to the frontend dashboard.
"""

import subprocess, json, os, time
from flask import Flask, jsonify, send_from_directory, abort
from functools import lru_cache

app = Flask(__name__, static_folder=".")
BASE = os.path.dirname(os.path.abspath(__file__))
BINARY = os.path.join(BASE, "SmartDeliveryJSON")

_cache = {"data": None, "ts": 0}
CACHE_TTL = 30  # seconds

def run_backend():
    """Run the C++ binary and return parsed JSON."""
    global _cache
    now = time.time()
    if _cache["data"] and (now - _cache["ts"]) < CACHE_TTL:
        return _cache["data"]

    if not os.path.exists(BINARY):
        raise FileNotFoundError(f"Binary not found: {BINARY}\nRun: make -f Makefile.json")

    result = subprocess.run(
        [BINARY],
        capture_output=True, text=True, timeout=30, cwd=BASE
    )
    if result.returncode != 0:
        raise RuntimeError(f"Backend failed:\n{result.stderr}")

    data = json.loads(result.stdout)
    _cache = {"data": data, "ts": now}
    return data

@app.route("/api/data")
def api_data():
    try:
        return jsonify(run_backend())
    except Exception as e:
        return jsonify({"error": str(e)}), 500

@app.route("/api/refresh")
def api_refresh():
    """Force re-run the backend."""
    _cache["ts"] = 0
    return api_data()

@app.route("/")
def index():
    return send_from_directory(BASE, "dashboard.html")

@app.route("/<path:filename>")
def static_files(filename):
    return send_from_directory(BASE, filename)

if __name__ == "__main__":
    print("\n  ╔══════════════════════════════════════════╗")
    print("  ║   SmartDelivery Dashboard Server        ║")
    print("  ║   http://localhost:5000                 ║")
    print("  ╚══════════════════════════════════════════╝\n")
    # Warm up the cache
    try:
        run_backend()
        print("  ✓ C++ backend executed successfully\n")
    except Exception as e:
        print(f"  ✗ Backend error: {e}\n")
    app.run(debug=False, port=5000)
