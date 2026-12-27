// Radio + MAVLink link to the FC (api/drone_link.py): status at 5 Hz, commands, global kill on the space bar.
import { useEffect, useState } from 'react';
import { socket } from '../shared/styles/scripts/socket';

export type LinkStatus = {
  joystick: { name: string | null, connected: boolean, channels: number[] },
  link: { ip: string | null, hb_age: number | null },
  fc: { armed: boolean, mode: string, battery: number | null, rc: number[], sysid: number | null, local: number[] | null },
  vision: { on: boolean, hz: number, count: number, age: number | null },
  override: boolean, kill_channel: number, log: string[],
  drone: number, drones: number[],     // FC sysid the radio / commands / mocap pose go to (= shape "Con N")
}

export type DroneLinkApi = ReturnType<typeof useDroneLink>

export default function useDroneLink() {
  const [status, setStatus] = useState<LinkStatus | null>(null)
  const cmd = (action: string, extra: object = {}) => socket.emit("link-cmd", { action, ...extra })
  const kill = () => cmd("kill")

  useEffect(() => {
    socket.on("drone-link", setStatus)
    // space bar = kill, on every page (not while typing in a field)
    const onKey = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement)?.tagName
      if (e.code === "Space" && tag !== "INPUT" && tag !== "TEXTAREA" && tag !== "SELECT") {
        e.preventDefault()
        kill()
      }
    }
    window.addEventListener("keydown", onKey)
    return () => { socket.off("drone-link"); window.removeEventListener("keydown", onKey) }
  }, [])

  const fcAlive = !!status && status.link.hb_age !== null && status.link.hb_age < 3
  return { status, cmd, kill, fcAlive }
}
