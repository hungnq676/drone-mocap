import { useEffect, useRef } from 'react';
import { Color, InstancedMesh, Object3D } from 'three';

// how many cameras see each point of the room (api /api/coverage): one small translucent cube per grid point.
// World (x, y, z up) is drawn at three.js (x, z, y).
export const COVERAGE_COLORS: { [n: number]: string } = { 1: "#ef4444", 2: "#f59e0b", 3: "#a3e635", 4: "#22c55e" }

export default function Coverage({ points, step, min }: { points: number[][], step: number, min: number }) {
  const ref = useRef<InstancedMesh>(null)
  const shown = points.filter(p => p[3] >= min)
  useEffect(() => {
    const mesh = ref.current
    if (!mesh) return
    const o = new Object3D(), c = new Color()
    shown.forEach(([x, y, z, n], i) => {
      o.position.set(x, z, y)
      o.updateMatrix()
      mesh.setMatrixAt(i, o.matrix)
      mesh.setColorAt(i, c.set(COVERAGE_COLORS[Math.min(n, 4)]))
    })
    mesh.instanceMatrix.needsUpdate = true
    if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true
  }, [points, min])
  if (!shown.length) return null
  return (
    <instancedMesh key={`${shown.length}-${min}`} ref={ref} args={[undefined, undefined, shown.length]}>
      <boxGeometry args={[step * 0.3, step * 0.3, step * 0.3]} />
      <meshBasicMaterial transparent opacity={0.45} depthWrite={false} />
    </instancedMesh>
  )
}
