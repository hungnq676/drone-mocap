import { BufferAttribute, BufferGeometry, EdgesGeometry, LineBasicMaterial, LineSegments } from "three";

export default function CameraWireframe({R, t, toWorldCoordsMatrix}: {R: Array<Array<number>>, t: Array<number>, toWorldCoordsMatrix: number[][]}) {
  const vertices = [
    [0,0,0],
    [1,0.85,1],
    [-1,0.85,1],
    [-1,-0.85,1],
    [1,-0.85,1]
  ];
  const indices = [0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1];

  // same chain as Cameras._to_world on the server, so the cameras sit where the triangulated points do:
  // camera frame -> first camera frame (R^T (v - t)) -> flip x, y -> toWorldCoordsMatrix (its output is already
  // world x, z, y: three.js has y up)
  const scaleFactor = 0.1  // frustum drawn 10 cm deep
  const toWorld = (v: number[]) => {
    const d = [v[0] * scaleFactor - t[0], v[1] * scaleFactor - t[1], v[2] * scaleFactor - t[2]]
    const p = [0, 1, 2].map(j => R[0][j] * d[0] + R[1][j] * d[1] + R[2][j] * d[2])
    const q = [-p[0], -p[1], p[2], 1]
    const m = toWorldCoordsMatrix.map(row => row[0] * q[0] + row[1] * q[1] + row[2] * q[2] + row[3] * q[3])
    return [m[0] / m[3], m[1] / m[3], m[2] / m[3]]  // = world (x, z, y), like Points.tsx
  }
  const transformedVertices = new Float32Array(vertices.map(toWorld).flat())

  const geometry = new BufferGeometry();
  geometry.setIndex(indices);
  geometry.setAttribute('position', new BufferAttribute(transformedVertices, 3));

  const wireframeGeo = new EdgesGeometry(geometry);
  const mat = new LineBasicMaterial({color: 0x38bdf8, linewidth: 2});


  return (
    <mesh>
      <lineSegments args={[wireframeGeo, mat]}/>
    </mesh>
  )
}