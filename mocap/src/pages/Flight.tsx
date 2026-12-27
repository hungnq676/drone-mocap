import Chart from '../components/chart';
import Scene3D from '../components/Scene3D';
import { DroneStatus } from './Calibration';
import RadioPanel from '../components/RadioPanel';
import { DroneLinkApi } from '../hooks/useDroneLink';
import { Mocap } from '../hooks/useMocap';
import { Drone, NUM_DRONES } from '../hooks/useDrone';

function Triple({ values, onChange }: { values: string[], onChange: (v: string[]) => void }) {
  return (
    <>
      {values.map((v, i) => (
        <input key={i} className="form-control form-control-sm" value={v}
          onChange={e => { const n = values.slice(); n[i] = e.target.value; onChange(n) }} />
      ))}
    </>
  )
}

export default function Flight({ mocap, drone, link }: { mocap: Mocap, drone: Drone, link: DroneLinkApi }) {
  const pid = drone.dronePID
  const setPid = (i: number, v: string) => { const n = pid.slice(); n[i] = v; drone.setDronePID(n) }
  const pidRow = (label: string, start: number) => (
    <div className="grid-row" key={label}>
      <span>{label}</span>
      {[0, 1, 2].map(k => <input key={k} className="form-control form-control-sm" value={pid[start + k]} onChange={e => setPid(start + k, e.target.value)} />)}
    </div>
  )
  return (
    <div className="page-grid flight">
      <RadioPanel link={link} />
      <section className="panel wide">
        <div className="panel-head">
          <h3>Đường bay 3D</h3>
          <span className="muted">xanh: đường đã bay (30 s gần nhất) · chữ X: drone · vạch đỏ: mũi · nét đứt: độ cao</span>
          <span className="spacer" />
          <button className="btn btn-sm btn-ghost" onClick={mocap.clearPoints}>Xoá đường bay</button>
        </div>
        {!mocap.locatingObjects && <p className="hint">Cần bật Định vị 3D và Nhận dạng drone (trang Tổng quan) để có đường bay.</p>}
        <div className="flight-scene">
          <Scene3D mocap={mocap} setpoints={drone.trajectoryPlanningSetpoints} height={560} />
          <div className="flight-side">
            <DroneStatus mocap={mocap} />
          </div>
        </div>
      </section>
      <section className="panel">
        <div className="panel-head">
          <h3>Drone</h3>
          <span className="spacer" />
          <button className="btn btn-danger btn-sm kill" onClick={drone.disarmAll}>DISARM TẤT CẢ</button>
        </div>
        {!mocap.triangulating && <p className="hint">Arm chỉ bật được khi đang định vị 3D (trang Tổng quan → Bật định vị 3D, Nhận dạng drone).</p>}
        {Array.from(Array(NUM_DRONES).keys()).map(i => (
          <div className={`drone-card ${drone.droneArmed[i] ? "armed" : ""}`} key={i}>
            <div className="drone-card-head">
              <b>Drone {i}</b>
              <span className={`pill ${drone.droneArmed[i] ? "bad" : "off"}`}>{drone.droneArmed[i] ? "ARMED" : "disarmed"}</span>
              <span className="muted">chế độ: {drone.motionPreset[i]}</span>
              <span className="spacer" />
              <button className={`btn btn-sm ${drone.droneArmed[i] ? "btn-danger" : "btn-outline-warning"}`}
                disabled={!mocap.triangulating && !drone.droneArmed[i]} onClick={() => drone.toggleArm(i)}>
                {drone.droneArmed[i] ? "Disarm" : "Arm"}</button>
            </div>
            <div className="grid-row">
              <span>Setpoint (m)</span>
              <Triple values={drone.droneSetpoint[i]} onChange={v => { const n = drone.droneSetpoint.slice(); n[i] = v; drone.setDroneSetpoint(n) }} />
            </div>
            <div className="btn-row">
              {[["setpoint", "Giữ setpoint"], ["circle", "Vòng tròn"], ["square", "Hình vuông"]].map(([k, label]) => (
                <button key={k} className={`btn btn-sm ${drone.motionPreset[i] === k ? "btn-info" : "btn-outline-info"}`} onClick={() => drone.setPreset(i, k)}>{label}</button>
              ))}
              <button className="btn btn-sm btn-outline-success" onClick={() => drone.land(i)}>Hạ cánh</button>
            </div>
          </div>
        ))}
      </section>

      <section className="panel">
        <div className="panel-head"><h3>PID &amp; trim</h3>
          <span className="spacer" />
          <select className="form-select form-select-sm w-auto" value={drone.currentDroneIndex} onChange={e => drone.setCurrentDroneIndex(parseInt(e.target.value))}>
            {Array.from(Array(NUM_DRONES).keys()).map(i => <option key={i} value={i}>Drone {i}</option>)}
          </select>
        </div>
        <div className="grid-row head"><span /><span>P</span><span>I</span><span>D</span></div>
        {pidRow("Vị trí XY", 0)}{pidRow("Vị trí Z", 3)}{pidRow("Yaw", 6)}{pidRow("Vận tốc XY", 9)}{pidRow("Vận tốc Z", 12)}
        <div className="grid-row">
          <span>Ground effect</span>
          <input className="form-control form-control-sm" value={pid[15]} onChange={e => setPid(15, e.target.value)} title="hệ số" />
          <input className="form-control form-control-sm" value={pid[16]} onChange={e => setPid(16, e.target.value)} title="offset" />
          <span />
        </div>
        {["X", "Y", "Z", "Yaw"].map((axis, k) => (
          <label className="slider" key={axis}>
            <span>Trim {axis} <b>{drone.droneTrim[k]}</b></span>
            <input type="range" className="form-range" min={-800} max={800} value={drone.droneTrim[k]}
              onChange={e => { const n = drone.droneTrim.slice(); n[k] = e.target.value; drone.setDroneTrim(n) }} />
          </label>
        ))}
      </section>

      <section className="panel">
        <div className="panel-head"><h3>Quỹ đạo</h3></div>
        <div className="grid-row head"><span /><span>X</span><span>Y</span><span>Z</span></div>
        <div className="grid-row"><span>Vận tốc max</span><Triple values={drone.trajectoryPlanningMaxVel} onChange={drone.setTrajectoryPlanningMaxVel} /></div>
        <div className="grid-row"><span>Gia tốc max</span><Triple values={drone.trajectoryPlanningMaxAccel} onChange={drone.setTrajectoryPlanningMaxAccel} /></div>
        <div className="grid-row"><span>Jerk max</span><Triple values={drone.trajectoryPlanningMaxJerk} onChange={drone.setTrajectoryPlanningMaxJerk} /></div>
        <p className="hint">Điểm: <code>[x0, y0, z0, x1, y1, z1, dừng tại điểm]</code> (drone 0, drone 1)</p>
        <textarea className="form-control form-control-sm mono" rows={6} value={drone.trajectoryPlanningWaypoints}
          onChange={e => drone.setTrajectoryPlanningWaypoints(e.target.value)} />
        <div className="btn-row end">
          <button className="btn btn-sm btn-outline-info" onClick={drone.previewTrajectory}>Xem trước</button>
          <button className="btn btn-sm btn-warning" onClick={drone.runTrajectory}>Chạy</button>
        </div>
      </section>

      <section className="panel wide">
        <div className="panel-head"><h3>Vị trí &amp; vận tốc</h3></div>
        <div className="chart-wrap">
          <Chart filteredObjectsRef={mocap.filteredObjects} droneSetpointHistoryRef={mocap.droneSetpointHistory}
            objectPointCount={mocap.objectPointCount} dronePID={pid.map(x => parseFloat(x))}
            droneArmed={drone.droneArmed} currentDroneIndex={drone.currentDroneIndex} />
        </div>
      </section>
    </div>
  )
}
