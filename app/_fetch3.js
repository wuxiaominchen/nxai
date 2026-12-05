
const fs = require("fs");
const files = [
  ["https://unpkg.com/three@0.128.0/build/three.min.js", "three.min.js"],
  ["https://unpkg.com/three@0.128.0/examples/js/controls/OrbitControls.js", "OrbitControls.js"],
  ["https://unpkg.com/three@0.128.0/examples/js/loaders/STLLoader.js", "STLLoader.js"],
];
(async () => {
  for (const [url, name] of files) {
    const r = await fetch(url);
    const t = await r.text();
    fs.writeFileSync("D:/deepsekk AIgzq1/nxai/app/web/" + name, t);
    console.log(name, r.status, t.length);
  }
})();
