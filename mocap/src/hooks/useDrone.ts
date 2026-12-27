// Drone control state and the messages sent to the ESP32 bridge (moved unchanged from the old App.tsx).
// Lives in App, not in the flight page, so the arm heartbeat and motion presets keep running on every page.
import { MutableRefObject, useEffect, useState } from 'react';
import { socket } from '../shared/styles/scripts/socket';

export const TRAJECTORY_PLANNING_TIMESTEP = 0.05
export const LAND_Z_HEIGHT = 0.075
export const NUM_DRONES = 2

export type Drone = ReturnType<typeof useDrone>

export default function useDrone(filteredObjects: MutableRefObject<any[][]>) {
  const [currentDroneIndex, setCurrentDroneIndex] = useState(0)
  const [droneArmed, setDroneArmed] = useState<boolean[]>(Array(NUM_DRONES).fill(false))
  const [dronePID, setDronePID] = useState(["1", "0", "0", "1.5", "0", "0", "0.3", "0.1", "0.05", "0.2", "0.03", "0.05", "0.3", "0.1", "0.05", "28", "-0.035"])
  const [droneSetpoint, setDroneSetpoint] = useState<string[][]>(Array.from(Array(NUM_DRONES), () => ["0", "0", "0"]))
  const [droneSetpointWithMotion, setDroneSetpointWithMotion] = useState<number[]>([0, 0, 0])
  const [droneTrim, setDroneTrim] = useState(["0", "0", "0", "0"])
  const [motionPreset, setMotionPreset] = useState<string[]>(Array(NUM_DRONES).fill("setpoint"))

  const [trajectoryPlanningMaxVel, setTrajectoryPlanningMaxVel] = useState(["1", "1", "1"])
  const [trajectoryPlanningMaxAccel, setTrajectoryPlanningMaxAccel] = useState(["1", "1", "1"])
  const [trajectoryPlanningMaxJerk, setTrajectoryPlanningMaxJerk] = useState(["0.5", "0.5", "0.5"])
  const [trajectoryPlanningWaypoints, setTrajectoryPlanningWaypoints] = useState("[\n[0.2,0.2,0.6,0,0,0.8,true],\n[-0.2,0.2,0.6,0.2,0.2,0.6,true],\n[-0.2,-0.2,0.5,0,0,0.4,true],\n[0.2,-0.2,0.5,-0.2,-0.2,0.6,true],\n[0.2,0.2,0.5,0,0,0.8,true]\n]")
  const [trajectoryPlanningSetpoints, setTrajectoryPlanningSetpoints] = useState<number[][][]>([])
  const [trajectoryPlanningRunStartTimestamp, setTrajectoryPlanningRunStartTimestamp] = useState(0)

  useEffect(() => {
    let count = 0
    socket.emit("arm-drone", { droneArmed, count, currentDroneIndex })
    const pingInterval = setInterval(() => {
      count += 1
      socket.emit("arm-drone", { droneArmed, count, currentDroneIndex })
    }, 500)
    return () => clearInterval(pingInterval)
  }, [droneArmed])

  useEffect(() => {
    for (let droneIndex = 0; droneIndex < NUM_DRONES; droneIndex++) {
      socket.emit("set-drone-pid", { dronePID, droneIndex })
    }
  }, [dronePID])

  useEffect(() => {
    socket.emit("set-drone-trim", { droneTrim, droneIndex: currentDroneIndex })
  }, [droneTrim])

  useEffect(() => {
    let timestamp = Date.now() / 1000
    const motionIntervals: ReturnType<typeof setInterval>[] = []

    for (let droneIndex = 0; droneIndex < NUM_DRONES; droneIndex++) {
      if (motionPreset[droneIndex] !== "setpoint") {
        motionIntervals.push(setInterval(() => {
          timestamp = Date.now() / 1000
          let tempDroneSetpoint = [] as number[]

          switch (motionPreset[droneIndex]) {
            case "circle": {
              const radius = 0.3
              const period = 10
              // drones doing circles demo
              tempDroneSetpoint = droneIndex === 0
                ? [radius * Math.cos(timestamp * 2 * Math.PI / period), radius * Math.sin(timestamp * 2 * Math.PI / period), parseFloat(droneSetpoint[droneIndex][2])]
                : [0, radius * Math.cos(timestamp * 2 * Math.PI / period), parseFloat(droneSetpoint[droneIndex][2]) + radius * Math.sin(timestamp * 2 * Math.PI / period)]
              socket.emit("set-drone-setpoint", { "droneSetpoint": tempDroneSetpoint, droneIndex })
              break;
            }
            case "square": {
              const size = 0.2
              const period = 20
              const offset = [[1, 1], [1, -1], [-1, -1], [-1, 1]][Math.floor((timestamp * 4) / period) % 4]
              tempDroneSetpoint = [
                parseFloat(droneSetpoint[droneIndex][0]) + (offset[0] * size),
                parseFloat(droneSetpoint[droneIndex][1]) + (offset[1] * size),
                parseFloat(droneSetpoint[droneIndex][2])
              ]
              socket.emit("set-drone-setpoint", { "droneSetpoint": tempDroneSetpoint, droneIndex })
              break;
            }
            case "plannedTrajectory": {
              const index = Math.floor((timestamp - trajectoryPlanningRunStartTimestamp) / TRAJECTORY_PLANNING_TIMESTEP)
              if (index < trajectoryPlanningSetpoints.length) {
                tempDroneSetpoint = trajectoryPlanningSetpoints[droneIndex][index]
                socket.emit("set-drone-setpoint", { "droneSetpoint": tempDroneSetpoint, droneIndex })
              } else {
                const newMotionPreset = motionPreset.slice()
                newMotionPreset[droneIndex] = "setpoint"
                setMotionPreset(newMotionPreset)
              }
              break;
            }
            default:
              break;
          }

          if (droneIndex === currentDroneIndex) {
            setDroneSetpointWithMotion(tempDroneSetpoint)
          }
        }, TRAJECTORY_PLANNING_TIMESTEP * 1000))
      } else {
        if (droneIndex === currentDroneIndex) {
          setDroneSetpointWithMotion(droneSetpoint[droneIndex].map(x => parseFloat(x)))
        }
        socket.emit("set-drone-setpoint", { "droneSetpoint": droneSetpoint[droneIndex], droneIndex })
      }
    }

    return () => motionIntervals.forEach(clearInterval)
  }, [motionPreset, droneSetpoint, trajectoryPlanningRunStartTimestamp])

  const planTrajectory = async (waypoints: object, maxVel: number[], maxAccel: number[], maxJerk: number[], timestep: number) => {
    const fetchResponse = await fetch(`http://${window.location.hostname}:3001/api/trajectory-planning`, {
      method: 'POST',
      headers: { Accept: 'application/json', 'Content-Type': 'application/json' },
      body: JSON.stringify({ waypoints, maxVel, maxAccel, maxJerk, timestep })
    });
    const data = await fetchResponse.json();
    return data.setpoints
  }

  const wait = async (ms: number) => new Promise(r => setTimeout(r, ms))

  const moveToPos = async (pos: number[], droneIndex: number) => {
    const last = filteredObjects.current[filteredObjects.current.length - 1]
    if (!last || !last[droneIndex]) return
    const waypoints = [[...last[droneIndex]["pos"], true], [...pos, true]]
    const setpoints = await planTrajectory(
      waypoints,
      trajectoryPlanningMaxVel.map(x => parseFloat(x)),
      trajectoryPlanningMaxAccel.map(x => parseFloat(x)),
      trajectoryPlanningMaxJerk.map(x => parseFloat(x)),
      TRAJECTORY_PLANNING_TIMESTEP
    )
    for (const setpoint of setpoints) {
      socket.emit("set-drone-setpoint", { "droneSetpoint": setpoint, droneIndex })
      setDroneSetpointWithMotion(setpoint)
      await wait(TRAJECTORY_PLANNING_TIMESTEP * 1000)
    }
  }

  const setPreset = (droneIndex: number, preset: string) => {
    const p = motionPreset.slice()
    p[droneIndex] = preset
    setMotionPreset(p)
  }

  const toggleArm = (droneIndex: number) => {
    const a = droneArmed.slice()
    a[droneIndex] = !a[droneIndex]
    setDroneArmed(a)
  }

  const disarmAll = () => setDroneArmed(Array(NUM_DRONES).fill(false))

  const land = async (droneIndex: number) => {
    await moveToPos([0, 0, LAND_Z_HEIGHT], droneIndex)
    setDroneArmed(a => a.map((v, i) => i === droneIndex ? false : v))
    setPreset(droneIndex, "setpoint")
  }

  const previewTrajectory = async () => {
    setTrajectoryPlanningSetpoints(await planTrajectory(
      JSON.parse(trajectoryPlanningWaypoints),
      trajectoryPlanningMaxVel.map(x => parseFloat(x)),
      trajectoryPlanningMaxAccel.map(x => parseFloat(x)),
      trajectoryPlanningMaxJerk.map(x => parseFloat(x)),
      TRAJECTORY_PLANNING_TIMESTEP
    ))
  }

  const runTrajectory = async () => {
    setMotionPreset(Array(NUM_DRONES).fill("none"))
    const initPos = JSON.parse(trajectoryPlanningWaypoints)[0].slice(0, 3)
    await Promise.all(Array.from(Array(NUM_DRONES).keys()).map(droneIndex => moveToPos(initPos, droneIndex)))
    setTrajectoryPlanningRunStartTimestamp(Date.now() / 1000)
    setMotionPreset(Array(NUM_DRONES).fill("plannedTrajectory"))
  }

  return {
    currentDroneIndex, setCurrentDroneIndex, droneArmed, toggleArm, disarmAll, dronePID, setDronePID,
    droneSetpoint, setDroneSetpoint, droneSetpointWithMotion, droneTrim, setDroneTrim, motionPreset, setPreset, land,
    trajectoryPlanningMaxVel, setTrajectoryPlanningMaxVel, trajectoryPlanningMaxAccel, setTrajectoryPlanningMaxAccel,
    trajectoryPlanningMaxJerk, setTrajectoryPlanningMaxJerk, trajectoryPlanningWaypoints, setTrajectoryPlanningWaypoints,
    trajectoryPlanningSetpoints, previewTrajectory, runTrajectory,
  }
}
