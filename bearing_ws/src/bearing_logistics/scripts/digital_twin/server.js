// Zero-dependency local HTTP server for the Bearing Vision AMR 3D Digital Twin.
// Serves the repo root (read-only) so the browser can load real STL/DAE/URDF/JSON/YAML/PNG assets.
// Usage: node bearing_ws/src/bearing_logistics/scripts/digital_twin/server.js
const http = require("http");
const fs = require("fs");
const path = require("path");

const REPO_ROOT = path.resolve(__dirname, "..", "..", "..", "..", "..");
const PORT = Number(process.env.PORT || 8787);

const MIME = {
  ".html": "text/html; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".mjs": "application/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".yaml": "text/plain; charset=utf-8",
  ".yml": "text/plain; charset=utf-8",
  ".urdf": "application/xml; charset=utf-8",
  ".xacro": "application/xml; charset=utf-8",
  ".dae": "model/vnd.collada+xml",
  ".stl": "application/octet-stream",
  ".png": "image/png",
  ".jpg": "image/jpeg",
  ".jpeg": "image/jpeg",
  ".svg": "image/svg+xml",
};

const server = http.createServer((req, res) => {
  const urlPath = decodeURIComponent((req.url || "/").split("?")[0]);
  if (urlPath === "/" || urlPath === "/index.html") {
    const htmlPath = path.join(__dirname, "index.html");
    res.writeHead(200, { "Content-Type": MIME[".html"], "Cache-Control": "no-store" });
    fs.createReadStream(htmlPath).pipe(res);
    return;
  }

  // Strictly confine static reads inside REPO_ROOT
  const rel = urlPath.replace(/^\/+/, "");
  const resolved = path.resolve(REPO_ROOT, rel);
  if (!resolved.startsWith(REPO_ROOT + path.sep)) {
    res.writeHead(403);
    res.end("Forbidden");
    return;
  }

  fs.stat(resolved, (err, st) => {
    if (err || !st.isFile()) {
      res.writeHead(404);
      res.end("Not found: " + urlPath);
      return;
    }
    const ext = path.extname(resolved).toLowerCase();
    res.writeHead(200, {
      "Content-Type": MIME[ext] || "application/octet-stream",
      "Cache-Control": "no-store",
    });
    fs.createReadStream(resolved).pipe(res);
  });
});

server.listen(PORT, "127.0.0.1", () => {
  console.log(`3D Digital Twin running at http://127.0.0.1:${PORT}/`);
  console.log(`Serving assets read-only from: ${REPO_ROOT}`);
});
