// Ground station for the low-cost mocap: overview, cameras, step-by-step calibration, flight control.
// (the original single-page layout is kept in App.tsx.bak-classic)
import { useEffect, useRef, useState } from 'react';
import CameraStrip from './components/CameraStrip';
import useMocap from './hooks/useMocap';
import useDrone from './hooks/useDrone';
import useDroneLink from './hooks/useDroneLink';
import Overview from './pages/Overview';
import Cameras from './pages/Cameras';
import Calibration, { calibSteps } from './pages/Calibration';
import Flight from './pages/Flight';

const PAGES = [
  { key: "overview", label: "Tổng quan", icon: "◎" },
  { key: "cameras", label: "Camera", icon: "◉" },
  { key: "calib", label: "Hiệu chỉnh", icon: "⌖" },
  { key: "flight", label: "Bay", icon: "✈" },
]

function Clock() {
  const [now, setNow] = useState(new Date())
  useEffect(() => { const iv = setInterval(() => setNow(new Date()), 1000); return () => clearInterval(iv) }, [])
  return <span className="clock mono">{now.toLocaleTimeString("vi-VN")}</span>
}

export default function App() {
  const setpointRef = useRef<number[]>([0, 0, 0])
  const mocap = useMocap(setpointRef)
  const drone = useDrone(mocap.filteredObjects)
  const link = useDroneLink()
  setpointRef.current = drone.droneSetpointWithMotion
  const streamImg = useRef<HTMLImageElement>(null)
  const [page, setPage] = useState(() => { try { return localStorage.getItem("gcs-page") || "overview" } catch { return "overview" } })
  useEffect(() => { try { localStorage.setItem("gcs-page", page) } catch { /* private mode */ } }, [page])

  const steps = calibSteps(mocap.calibStatus).filter(s => s.status !== "info")
  const calibDone = steps.filter(s => s.status === "done").length
  const fcArmed = link.fcAlive && !!link.status?.fc.armed
  const anyArmed = drone.droneArmed.some(a => a) || fcArmed
  const killAll = () => { link.kill(); drone.disarmAll() }

  return (
    <div className="gcs">
      <header className="topbar">
        <div className="brand"><span className="logo">◈</span> MOCAP <small>trạm điều khiển</small></div>
        <div className="status">
          <span className={`pill ${mocap.connected ? "ok" : "bad"}`}>Server {mocap.connected ? "online" : "mất kết nối"}</span>
          <span className={`pill ${mocap.streamRunning ? (mocap.fps > 80 ? "ok" : "warn") : "off"}`}>
            Camera {mocap.streamRunning ? `${mocap.fps} fps` : "tắt"}</span>
          <span className={`pill ${mocap.triangulating ? "ok" : "off"}`}>Định vị 3D {mocap.triangulating ? "bật" : "tắt"}</span>
          <span className={`pill ${calibDone === steps.length ? "ok" : "warn"}`} onClick={() => setPage("calib")} role="button">
            Hiệu chỉnh {calibDone}/{steps.length}</span>
          <span className={`pill ${link.fcAlive ? "ok" : "off"}`}>Drone {link.fcAlive ? link.status?.fc.mode : "chưa nối"}</span>
          <span className={`pill ${link.status?.joystick.connected ? "ok" : "off"}`}>Tay cầm {link.status?.joystick.connected ? "có" : "chưa cắm"}</span>
          <span className={`pill ${anyArmed ? "bad blink" : "off"}`}>{anyArmed ? "ARMED" : "Disarmed"}</span>
        </div>
        <Clock />
      </header>

      <nav className="sidebar">
        {PAGES.map(p => (
          <button key={p.key} className={page === p.key ? "active" : ""} onClick={() => setPage(p.key)}>
            <span className="icon">{p.icon}</span><span>{p.label}</span>
          </button>
        ))}
        <button className="kill" onClick={killAll} title="tắt động cơ ngay (phím Space)"><span className="icon">⏻</span><span>KILL</span></button>
      </nav>

      <main className="content">
        {!mocap.connected && (
          <div className="callout bad">Không kết nối được server. Chạy: <code>cd ~/RL/mocap/Low-Cost-Mocap/computer_code/api &amp;&amp; ~/miniconda3/envs/mocap/bin/python index.py</code></div>
        )}
        <CameraStrip mocap={mocap} imgRef={streamImg} />
        {page === "overview" && <Overview mocap={mocap} drone={drone} goCalib={() => setPage("calib")} />}
        {page === "cameras" && <Cameras mocap={mocap} imgRef={streamImg} />}
        {page === "calib" && <Calibration mocap={mocap} />}
        {page === "flight" && <Flight mocap={mocap} drone={drone} link={link} />}
      </main>
    </div>
  )
}
