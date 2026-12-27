import { MutableRefObject } from 'react';
import { Line } from '@react-three/drei';

const MAX_PATH_POINTS = 3000      // about 30 s at 100 Hz
const COLORS = ["#38bdf8", "#f59e0b", "#a78bfa", "#f472b6"]

// flight path of each drone (Kalman filtered position) and the drone itself at its newest pose:
// an X for the arms, a red line for the nose and a dashed line down to the floor to read the height.
// World (x, y, z up) is drawn at three.js (x, z, y).
export default function DronePath({ filteredObjectsRef, count }: { filteredObjectsRef: MutableRefObject<any[][]>, count: number }) {
  void count  // re-render tick
  const frames = filteredObjectsRef.current.slice(-MAX_PATH_POINTS)
  const paths: { [i: number]: [number, number, number][] } = {}
  const last: { [i: number]: any } = {}
  for (const frame of frames) {
    for (const o of frame) {
      (paths[o.droneIndex] ||= []).push([o.pos[0], o.pos[2], o.pos[1]])
      last[o.droneIndex] = o
    }
  }
  return (
    <>
      {Object.entries(paths).map(([i, pts]) => pts.length > 1 && (
        <Line key={`p${i}`} points={pts} color={COLORS[+i % COLORS.length]} lineWidth={2} />
      ))}
      {Object.entries(last).map(([i, o]) => (
        <group key={`d${i}`} position={[o.pos[0], o.pos[2], o.pos[1]]} rotation={[0, o.heading, 0]}>
          <Line points={[[-0.08, 0, -0.08], [0.08, 0, 0.08]]} color="#e2e8f0" lineWidth={3} />
          <Line points={[[-0.08, 0, 0.08], [0.08, 0, -0.08]]} color="#e2e8f0" lineWidth={3} />
          <Line points={[[0, 0, 0], [0.15, 0, 0]]} color="#ef4444" lineWidth={4} />
          <Line points={[[0, 0, 0], [0, -o.pos[2], 0]]} color={COLORS[+i % COLORS.length]} lineWidth={1} dashed dashSize={0.03} gapSize={0.03} />
        </group>
      ))}
    </>
  )
}
