// Connection to the mocap server (index.py): camera stream, live triangulation, calibration messages.
import { useEffect, useRef, useState } from 'react';
import { socket } from '../shared/styles/scripts/socket';

export const API = `http://${window.location.hostname}:3001`
const MAX_FRAMES_KEPT = 3000   // live points drawn in the 3D view (about 30 s at 100 fps)

export type CalibStatus = {
  intrinsics: { [name: string]: { rms: number, date?: string, images?: number, port?: string } },
  pose: { stats?: { median_px: number, p90_px: number, points: number, per_camera_median_px: number[] }, points?: string, note?: string } | null,
  scale: { m_per_unit: number, note: string } | null,
  world: { note: string } | null,
  sync: { applied: boolean, note?: string, offset_s?: { [k: string]: number }, readout_s?: number } | null,
  drone?: DroneModel | null,
  drones?: DroneModel[],
}

// one learned marker shape; its position in the list is the droneIndex of the tracked objects
export type DroneModel = { id: number, name: string, n_markers: number, date?: string, info: any }

export type LearnState = { status: "idle" | "recording" | "result" | "error" | "saved", frames?: number, info?: any, error?: string, id?: number | null }

export type CornerState = {
  status: "idle" | "recording" | "result" | "error" | "saved",
  points?: number, result?: any, error?: string, file?: string, backup?: string,
}

export type Mocap = ReturnType<typeof useMocap>

export default function useMocap(setpointRef: React.MutableRefObject<number[]>) {
  const [connected, setConnected] = useState(socket.connected)
  const [streamRunning, setStreamRunning] = useState(false)
  const [fps, setFps] = useState(0)
  const [exposure, setExposure] = useState(1)
  const [gain, setGain] = useState(1)
  const [threshold, setThreshold] = useState(40)

  const [cameraPoses, setCameraPoses] = useState<any[]>([])
  const [toWorldCoordsMatrix, setToWorldCoordsMatrix] = useState<number[][]>([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])

  const [triangulating, setTriangulating] = useState(false)
  const [locatingObjects, setLocatingObjects] = useState(false)
  const objectPoints = useRef<number[][][]>([])
  const objectPointErrors = useRef<number[][]>([])
  const filteredObjects = useRef<any[][]>([])
  const droneSetpointHistory = useRef<number[][]>([])
  const lastPointTime = useRef(0)
  const [objectPointCount, setObjectPointCount] = useState(0)   // re-render tick, ~20 Hz

  // camera pose step
  const [capturingPose, setCapturingPose] = useState(false)
  const posePoints = useRef<(number | null)[][][]>([])
  const [poseSeen, setPoseSeen] = useState<number[]>([])
  const [poseResult, setPoseResult] = useState<any>(null)
  const [poseComputing, setPoseComputing] = useState(false)
  const [calibLog, setCalibLog] = useState<string[]>([])

  const [corner, setCorner] = useState<CornerState>({ status: "idle" })
  const [learn, setLearn] = useState<LearnState>({ status: "idle" })
  const lastObjects = useRef<{ [droneIndex: number]: any }>({})     // newest raw fit of each drone (markers matched, rms)
  const [calibStatus, setCalibStatus] = useState<CalibStatus | null>(null)

  // the server forgets triangulation / drone locating when it restarts: send them again on reconnect
  const liveRef = useRef({ triangulating: false, locating: false, cameraPoses: [] as any[], toWorld: [] as number[][] })

  const refreshStatus = () => fetch(`${API}/api/calib-status`).then(r => r.json()).then(setCalibStatus).catch(() => setCalibStatus(null))

  useEffect(() => {
    const onConnect = () => {
      setConnected(true)
      socket.emit("get-saved-state")
      refreshStatus()
      const live = liveRef.current
      if (live.triangulating) {
        socket.emit("triangulate-points", { startOrStop: "start", cameraPoses: live.cameraPoses, toWorldCoordsMatrix: live.toWorld })
        if (live.locating) socket.emit("locate-objects", { startOrStop: "start" })
      }
    }
    const onDisconnect = () => setConnected(false)
    socket.on("connect", onConnect)
    socket.on("disconnect", onDisconnect)
    socket.on("fps", d => setFps(d["fps"]))
    socket.on("camera-pose", d => { if (d["camera_poses"]) setCameraPoses(d["camera_poses"]) })
    socket.on("to-world-coords-matrix", d => setToWorldCoordsMatrix(d["to_world_coords_matrix"]))
    socket.on("object-points", d => {
      objectPoints.current.push(d["object_points"])
      objectPointErrors.current.push(d["errors"])
      if (d["filtered_objects"].length !== 0) filteredObjects.current.push(d["filtered_objects"])
      for (const o of d["objects"] ?? []) lastObjects.current[o.droneIndex ?? 0] = { ...o, t: Date.now() }
      droneSetpointHistory.current.push(setpointRef.current)
      if (filteredObjects.current.length > 2 * MAX_FRAMES_KEPT) {
        filteredObjects.current.splice(0, MAX_FRAMES_KEPT)
        droneSetpointHistory.current.splice(0, MAX_FRAMES_KEPT)
      }
      if (objectPoints.current.length > MAX_FRAMES_KEPT) {
        objectPoints.current.splice(0, 500)
        objectPointErrors.current.splice(0, 500)
      }
      lastPointTime.current = Date.now()
    })
    socket.on("image-points", d => { posePoints.current.push(d) })
    socket.on("calib-log", d => setCalibLog(l => [...l.slice(-200), d["msg"]]))
    socket.on("pose-result", d => { setPoseResult(d); setPoseComputing(false); refreshStatus() })
    socket.on("learn-drone", d => {
      setLearn(l => ({ ...l, ...d }))
      if (d.status === "saved") refreshStatus()
    })
    socket.on("corner-calib", d => {
      setCorner(c => ({ ...c, ...d }))
      if (d.status === "saved") refreshStatus()
    })
    socket.emit("get-saved-state")
    refreshStatus()
    setConnected(socket.connected)  // the first connect can happen before this listener exists
    // one re-render tick at 20 Hz instead of one per message at 100 Hz
    const tick = setInterval(() => {
      setObjectPointCount(objectPoints.current.length + filteredObjects.current.length * 1e6)
      setPoseSeen(seen => {
        const n = posePoints.current.length
        if (n === 0 && seen.length === 0) return seen
        const counts = (posePoints.current[0] || []).map((_, c) => posePoints.current.filter(f => f[c] && f[c][0] !== null).length)
        return counts.join() === seen.join() ? seen : counts
      })
    }, 50)
    return () => {
      clearInterval(tick)
      for (const ev of ["connect", "disconnect", "fps", "camera-pose", "to-world-coords-matrix", "object-points",
        "image-points", "calib-log", "pose-result", "corner-calib", "learn-drone"]) socket.off(ev)
    }
  }, [])

  liveRef.current = { triangulating, locating: locatingObjects, cameraPoses, toWorld: toWorldCoordsMatrix }

  // send after React has stored the new value: emitting from the form's onChange sent the previous one
  useEffect(() => {
    socket.emit("update-camera-settings", { exposure, gain, threshold })
  }, [exposure, gain, threshold])

  const startTriangulation = () => {
    if (triangulating) return
    objectPoints.current = []
    objectPointErrors.current = []
    filteredObjects.current = []
    droneSetpointHistory.current = []
    socket.emit("triangulate-points", { startOrStop: "start", cameraPoses, toWorldCoordsMatrix })
    setTriangulating(true)
  }
  const stopTriangulation = () => {
    socket.emit("triangulate-points", { startOrStop: "stop", cameraPoses, toWorldCoordsMatrix })
    setTriangulating(false)
    if (locatingObjects) {
      socket.emit("locate-objects", { startOrStop: "stop" })
      setLocatingObjects(false)
    }
  }
  const toggleLocateObjects = () => {
    socket.emit("locate-objects", { startOrStop: locatingObjects ? "stop" : "start" })
    setLocatingObjects(!locatingObjects)
  }
  const clearPoints = () => {
    objectPoints.current = []
    objectPointErrors.current = []
    filteredObjects.current = []
    droneSetpointHistory.current = []
  }

  // camera pose step: needs the stream but not triangulation (the server sends image points only then)
  const startPoseCapture = () => {
    if (triangulating) stopTriangulation()
    posePoints.current = []
    setPoseSeen([])
    setPoseResult(null)
    socket.emit("capture-points", { startOrStop: "start" })
    setCapturingPose(true)
  }
  const stopPoseCapture = () => {
    socket.emit("capture-points", { startOrStop: "stop" })
    setCapturingPose(false)
  }
  const computePose = () => {
    setPoseComputing(true)
    setPoseResult(null)
    setCalibLog([])
    socket.emit("calculate-camera-pose", { cameraPoints: posePoints.current })
  }

  // floor / origin / scale step
  const cornerAction = (action: string, opts: object = {}) => socket.emit("corner-calib", { action, ...opts })
  const learnAction = (action: string, opts: object = {}) => socket.emit("learn-drone", { action, ...opts })

  return {
    connected, streamRunning, setStreamRunning, fps, exposure, setExposure, gain, setGain, threshold, setThreshold,
    cameraPoses, toWorldCoordsMatrix, triangulating, startTriangulation, stopTriangulation, locatingObjects,
    toggleLocateObjects, objectPoints, objectPointErrors, filteredObjects, droneSetpointHistory, objectPointCount,
    lastPointTime, clearPoints, capturingPose, startPoseCapture, stopPoseCapture, posePoints, poseSeen, computePose,
    poseComputing, poseResult, calibLog, corner, setCorner, cornerAction, calibStatus, refreshStatus,
    learn, setLearn, learnAction, lastObjects,
  }
}
