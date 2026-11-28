// Build a CadCraft 0.10 DXF from the grouped, millimetre-scale assembly defined
// by planar.json. Each part has shared vertices and ordered face boundary loops.
// Usage: node make_cadcraft.mjs planar.json EXP-Pedal.dxf
import assert from 'node:assert/strict';
import { readFile, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';

const library = process.env.CADCRAFT_LIBRARY || '/Applications/CadCraft Studio.app/Contents/Resources/app/apps/cadcraft/assets/apps/cadcraft/0.10';
const loadModule = (name) => import(pathToFileURL(join(library, name)).href);
const [{ Doc }, { readDxf, writeDxf }, { vAdd, fAdd, softenEdges }, { ident }, { solidsOf }] = await Promise.all([
  loadModule('doc.js'), loadModule('dxf.js'), loadModule('m3d/model.js'),
  loadModule('m3d/vec.js'), loadModule('model3d.js'),
]);

const args = process.argv.slice(2).filter(arg => arg !== '--');
if (args.length !== 2) throw new Error('Usage: node make_cadcraft.mjs planar.json EXP-Pedal.dxf');
const [input, output] = args;
const source = JSON.parse(await readFile(input, 'utf8'));
const styles = new Map([
  ['Base', { title: '베이스 (Base)', color: '#898989' }],
  ['Treadle', { title: '발판 (Treadle)', color: '#898989' }],
  ['Crank', { title: '축 레버 (Crank)', color: '#898989' }],
  ['Link', { title: '연결대 (Link)', color: '#898989' }],
]);
assert.equal(source.units, 'mm');
assert.deepEqual(source.parts.map(p => p.name).sort(), [...styles.keys()].sort());

const doc = new Doc();
doc.meta.units = 'millimeters';
for (const part of source.parts) {
  // The drawing works in mm; CadCraft's solid kernel stores metres.
  const { title, color } = styles.get(part.name);
  const def = doc.model3d.newDef('group', title);
  // Vertex indices already encode the closed topology of the solid, including
  // the short edges where chamfers intersect. Preserve them exactly on import.
  const vertexIds = part.vertices.map(p => vAdd(def, p.map(x => x / 1000)));
  for (const {loops} of part.faces) {
    fAdd(def, loops.map(loop => loop.map(index => vertexIds[index])), color);
  }
  softenEdges(def, def.edges.keys(), 20);
  doc.model3d.place(doc.model3d.root, def.id, ident());
}

const solids = solidsOf(doc.model3d);
for (const sourcePart of source.parts) {
  const part = solids.find(s => s.name === styles.get(sourcePart.name).title);
  assert.ok(part?.closed && part.volume > 0, 'Open solid: ' + sourcePart.name);
  assert.ok(Math.abs(part.volume * 1e9 - sourcePart.volume) < .05, 'CAD volume differs from STL');
}
const base = solids.find(s => s.name === styles.get('Base').title);
const [x0, y0] = base.bbox.min.map(x => x * 1000);
const [x1, y1] = base.bbox.max.map(x => x * 1000);

// Reuse the outline drawn in the desktop app with RECTANG and FILLET. Its arcs
// stay true polyline arcs, so the 2D construction can be edited independently.
const sketchPath = new URL('./01-base-sketch.dxf', import.meta.url);
const sketchFile = readDxf(await readFile(sketchPath, 'utf8'));
const footprint = sketchFile.entities.find(e => e.type === 'poly' && e.closed);
assert.ok(footprint && footprint.pts.length === 8, 'Missing rounded construction sketch');
const xs = footprint.pts.map(p => p.x), ys = footprint.pts.map(p => p.y);
assert.ok(Math.abs(Math.min(...xs)-x0) < .001 && Math.abs(Math.max(...xs)-x1) < .001);
assert.ok(Math.abs(Math.min(...ys)-y0) < .001 && Math.abs(Math.max(...ys)-y1) < .001);
doc.addLayer({ name: 'BASE-OUTLINE', color: 4 });
doc.change('Base footprint', () => doc.add({
  type: 'poly', layer: 'BASE-OUTLINE', closed: true, pts: footprint.pts,
}));
// Look from the mechanism side and above. Coordinates are metres, with Z up.
doc.model3d.savedView = {
  eye: [-.090, .345, .243], target: [(x0+x1)/2000, (y0+y1)/2000, .025],
  persp: false, fov: 35, style: 'shaded',
};

const encoded = writeDxf(doc).text;
const restored = new Doc();
restored.load(readDxf(encoded));
const reopened = solidsOf(restored.model3d);
assert.equal(reopened.length, solids.length);
for (const original of solids) {
  const copy = reopened.find(s => s.name === original.name);
  assert.ok(copy?.closed, 'CadCraft could not reopen closed solid: ' + original.name);
  assert.equal(copy.faces, original.faces);
  assert.ok(Math.abs(copy.volume - original.volume) < 1e-12);
  for (const bound of ['min','max']) {
    copy.bbox[bound].forEach((x, i) => assert.ok(Math.abs(x - original.bbox[bound][i]) < 1e-9));
  }
}
const sketch = [...restored.model.values()].find(e => e.layer === 'BASE-OUTLINE');
assert.ok(sketch?.closed && sketch.pts.length === 8 && sketch.pts.filter(p => p.b > 0).length === 4,
  'Rounded two-dimensional outline failed roundtrip');
assert.equal(restored.model3d.savedView?.style, 'shaded');
for (const {title, color} of styles.values()) {
  const def = [...restored.model3d.defs.values()].find(d => d.name === title);
  assert.ok(def && [...def.faces.values()].every(f => f.color === color), 'Face colors missing: ' + title);
}
await writeFile(output, encoded, 'utf8');
for (const {name, faces, volume} of reopened) {
  console.log(name + '  ' + faces + ' faces, ' + (volume * 1e9).toFixed(2) + ' mm³, closed');
}
