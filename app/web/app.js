/* nxai viewport — three.js 场景与 Python 侧的通信
 *
 * 方向 A  Python -> JS : page.runJavaScript("NXAI.xxx(...)")
 * 方向 B  JS -> Python : console.log('NXAI_EVT:' + JSON.stringify({...}))
 *           由 QWebEnginePage.javaScriptConsoleMessage 截获，前缀过滤即可
 * 不依赖 QWebChannel，少一个 js 文件、少一条通道要调。
 */
(function () {
  'use strict';

  var canvas = document.getElementById('c');
  var hudEmpty = document.getElementById('empty');

  var renderer = new THREE.WebGLRenderer({ canvas: canvas, antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(window.innerWidth, window.innerHeight, false);
  if (THREE.sRGBEncoding !== undefined) renderer.outputEncoding = THREE.sRGBEncoding;

  var scene = new THREE.Scene();
  scene.background = new THREE.Color(0x171a1f);

  // OCC 是 Z 向上，three.js 是 Y 向上：把整个 root 转 -90°，数据不用改
  var root = new THREE.Group();
  root.rotation.x = -Math.PI / 2;
  scene.add(root);

  scene.add(new THREE.AmbientLight(0xffffff, 0.62));
  var key = new THREE.DirectionalLight(0xffffff, 0.95); key.position.set(1.0, 1.3, 0.9); scene.add(key);
  var fill = new THREE.DirectionalLight(0x9db8e0, 0.38); fill.position.set(-1.0, 0.5, -0.9); scene.add(fill);
  var rim = new THREE.DirectionalLight(0xffd9a0, 0.22); rim.position.set(0.2, -0.9, 0.6); scene.add(rim);

  var grid = new THREE.GridHelper(400, 40, 0x2b333d, 0x222831);
  if (grid.material) { grid.material.transparent = true; grid.material.opacity = 0.75; }
  root.add(grid);

  var camera = null, persp, ortho, controls;
  var isOrtho = false;

  function makeCameras() {
    var asp = window.innerWidth / Math.max(1, window.innerHeight);
    persp = new THREE.PerspectiveCamera(42, asp, 0.05, 50000);
    ortho = new THREE.OrthographicCamera(-60 * asp, 60 * asp, 60, -60, -5000, 50000);
    persp.position.set(120, 95, 140);
    ortho.position.set(120, 95, 140);
    camera = persp;
  }
  makeCameras();

  controls = new THREE.OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.09;
  controls.screenSpacePanning = true;
  controls.target.set(0, 0, 0);

  var modelGroup = null;
  var mesh = null, edges = null;
  var wireframe = false;
  var lastBox = null;

  function emit(obj) { console.log('NXAI_EVT:' + JSON.stringify(obj)); }

  function disposeGroup(g) {
    if (!g) return;
    g.traverse(function (o) {
      if (o.geometry) o.geometry.dispose();
      if (o.material) {
        if (Array.isArray(o.material)) o.material.forEach(function (m) { m.dispose(); });
        else o.material.dispose();
      }
    });
    if (g.parent) g.parent.remove(g);
  }

  /* positions: flat [x,y,z,...]  indices: flat [a,b,c,...]  edges: flat segment pairs [x1,y1,z1,x2,y2,z2,...] */
  function loadModel(payload) {
    disposeGroup(modelGroup);
    modelGroup = new THREE.Group();
    root.add(modelGroup);

    var pos = payload.positions || [];
    var idx = payload.indices || [];
    if (pos.length >= 9 && idx.length >= 3) {
      var geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
      geo.setIndex(idx);
      geo.computeVertexNormals();
      geo.computeBoundingBox();
      var mat = new THREE.MeshStandardMaterial({
        color: 0xb8c6d9, metalness: 0.28, roughness: 0.42,
        flatShading: false, side: THREE.DoubleSide, wireframe: wireframe
      });
      mesh = new THREE.Mesh(geo, mat);
      mesh.name = 'solid';
      modelGroup.add(mesh);
      lastBox = geo.boundingBox.clone();
    } else {
      mesh = null;
      lastBox = null;
    }

    var seg = payload.edges || [];
    if (seg.length >= 6) {
      var eg = new THREE.BufferGeometry();
      eg.setAttribute('position', new THREE.Float32BufferAttribute(seg, 3));
      var em = new THREE.LineBasicMaterial({ color: 0x0d1014, transparent: true, opacity: 0.85 });
      edges = new THREE.LineSegments(eg, em);
      edges.name = 'edges';
      modelGroup.add(edges);
      if (!lastBox) {
        eg.computeBoundingBox();
        lastBox = eg.boundingBox.clone();
      }
    } else {
      edges = null;
    }

    hudEmpty.style.display = lastBox ? 'none' : 'flex';
    if (lastBox) fit();
    emit({ type: 'loaded', tris: idx.length / 3, verts: pos.length / 3 });
  }

  function fit() {
    if (!lastBox) return;
    var c = new THREE.Vector3();
    lastBox.getCenter(c);
    var size = new THREE.Vector3();
    lastBox.getSize(size);
    var r = Math.max(size.length() * 0.5, 1);

    var dir = new THREE.Vector3(0.86, 0.62, 1.0).normalize();
    var dist = r / Math.sin((persp.fov * Math.PI / 180) / 2) * 1.15;
    var p = c.clone().add(dir.multiplyScalar(dist));

    persp.position.copy(p);
    ortho.position.copy(p);
    var half = r * 1.25;
    var asp = window.innerWidth / Math.max(1, window.innerHeight);
    ortho.left = -half * asp; ortho.right = half * asp;
    ortho.top = half; ortho.bottom = -half;
    ortho.zoom = 1; ortho.updateProjectionMatrix();
    persp.near = Math.max(r / 5000, 0.01); persp.far = r * 200; persp.updateProjectionMatrix();

    controls.target.copy(c);
    controls.update();
    renderer.render(scene, camera);
    emit({ type: 'fitted', radius: r });
  }

  function setWireframe(on) {
    wireframe = !!on;
    if (mesh && mesh.material) { mesh.material.wireframe = wireframe; mesh.material.needsUpdate = true; }
    if (edges) edges.visible = !wireframe;
    renderer.render(scene, camera);
  }

  function setProjection(kind) {
    var wantOrtho = (kind === 'ortho');
    if (wantOrtho === isOrtho) return;
    if (lastBox) {
      var c = new THREE.Vector3(); lastBox.getCenter(c);
      var d = camera.position.distanceTo(controls.target) || 100;
      var dir = camera.position.clone().sub(controls.target).normalize();
      var npos = c.clone().add(dir.multiplyScalar(d));
      (wantOrtho ? ortho : persp).position.copy(npos);
      controls.target.copy(c);
    }
    isOrtho = wantOrtho;
    camera = isOrtho ? ortho : persp;
    controls.object = camera;
    camera.updateProjectionMatrix();
    controls.update();
    renderer.render(scene, camera);
    emit({ type: 'projection', mode: kind });
  }

  function setView(name) {
    if (!lastBox) return;
    var c = new THREE.Vector3(); lastBox.getCenter(c);
    var size = new THREE.Vector3(); lastBox.getSize(size);
    var r = Math.max(size.length() * 0.5, 1);
    var dist = r / Math.sin((persp.fov * Math.PI / 180) / 2) * 1.2;
    var dirs = {
      front: new THREE.Vector3(0, -1, 0),
      back: new THREE.Vector3(0, 1, 0),
      top: new THREE.Vector3(0, 0, 1),
      bottom: new THREE.Vector3(0, 0, -1),
      right: new THREE.Vector3(1, 0, 0),
      left: new THREE.Vector3(-1, 0, 0),
      iso: new THREE.Vector3(0.86, 0.62, 1.0).normalize()
    };
    var d = dirs[name] || dirs.iso;
    var p = c.clone().add(d.clone().normalize().multiplyScalar(dist));
    camera.position.copy(p);
    if (isOrtho) {
      var half = r * 1.25;
      var asp = window.innerWidth / Math.max(1, window.innerHeight);
      ortho.left = -half * asp; ortho.right = half * asp; ortho.top = half; ortho.bottom = -half;
      ortho.updateProjectionMatrix();
    }
    controls.target.copy(c);
    controls.update();
    renderer.render(scene, camera);
  }

  var raycaster = new THREE.Raycaster();
  var pointer = new THREE.Vector2();
  var downAt = null;
  canvas.addEventListener('pointerdown', function (e) { downAt = { x: e.clientX, y: e.clientY }; });
  canvas.addEventListener('pointerup', function (e) {
    if (!downAt) return;
    var moved = Math.hypot(e.clientX - downAt.x, e.clientY - downAt.y);
    downAt = null;
    if (moved > 4 || !mesh) return;
    var rect = canvas.getBoundingClientRect();
    pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
    pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(pointer, camera);
    var hits = raycaster.intersectObject(mesh, false);
    if (hits.length) {
      var p = hits[0].point;
      emit({ type: 'pick', point: [p.x, p.y, p.z], tri: hits[0].faceIndex });
    }
  });

  function onResize() {
    var w = window.innerWidth, h = Math.max(1, window.innerHeight);
    renderer.setSize(w, h, false);
    var asp = w / h;
    if (persp) { persp.aspect = asp; persp.updateProjectionMatrix(); }
    if (ortho) {
      var half = (ortho.top || 60);
      ortho.left = -half * asp; ortho.right = half * asp;
      ortho.top = half; ortho.bottom = -half;
      ortho.updateProjectionMatrix();
    }
  }
  window.addEventListener('resize', onResize);

  function tick() {
    requestAnimationFrame(tick);
    controls.update();
    renderer.render(scene, camera);
  }

  window.NXAI = {
    loadModel: loadModel,
    fit: fit,
    setWireframe: setWireframe,
    setProjection: setProjection,
    setView: setView,
    screenshot: function () { return renderer.domElement.toDataURL('image/png'); }
  };

  onResize();
  tick();
  emit({ type: 'ready' });
})();