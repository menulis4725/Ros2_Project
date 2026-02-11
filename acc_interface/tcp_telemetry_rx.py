#!/usr/bin/env python3
import socket
import threading
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Float32


def _clean_line(s: str) -> str:
    # keep printable ASCII + comma/dot/minus; drop other control chars
    out = []
    for ch in s:
        o = ord(ch)
        if ch in ",.-" or (48 <= o <= 57) or (65 <= o <= 90) or (97 <= o <= 122) or ch == "_":
            out.append(ch)
        elif ch == " ":
            # ignore spaces
            pass
        # else drop
    return "".join(out)


def _parse_csv(line: str) -> Optional[dict]:
    """
    Supports 2 schemas:
    A) old (14 cols): ms,mode,phase,dist,speed_raw,speed_f,vL,vR,vsetCmd,vset,outL,outR,invL,invR
    B) new (13 cols): ms,profile,mode,phase,dist,speed_raw,speed_f,vL,vR,vsetCmd,vset,outL,outR
    """
    line = line.strip()
    if not line:
        return None

    # remove accidental non-printables (cat/serial artifacts)
    line = _clean_line(line)

    parts = [p.strip() for p in line.split(",") if p.strip() != ""]
    if len(parts) < 12:
        return None

    # detect schema B if 2nd field is alphabetic (LOAD/NOLOAD/...)
    schema_b = False
    if len(parts) >= 2 and any(c.isalpha() for c in parts[1]):
        schema_b = True

    try:
        if schema_b:
            # ms, profile, mode, phase, dist, speed_raw, speed_f, vL, vR, vsetCmd, vset, outL, outR
            if len(parts) < 13:
                return None
            ms = float(parts[0])
            profile = parts[1]
            mode = float(parts[2])
            phase = float(parts[3])
            dist_m = float(parts[4])
            speed_raw = float(parts[5])
            speed_f = float(parts[6])
            vL = float(parts[7])
            vR = float(parts[8])
            vset_cmd = float(parts[9])
            vset = float(parts[10])
            outL = float(parts[11])
            outR = float(parts[12])
            invL = 0.0
            invR = 0.0
        else:
            # ms, mode, phase, dist, speed_raw, speed_f, vL, vR, vsetCmd, vset, outL, outR, invL, invR
            if len(parts) < 12:
                return None
            ms = float(parts[0])
            profile = ""
            mode = float(parts[1])
            phase = float(parts[2])
            dist_m = float(parts[3])
            speed_raw = float(parts[4])
            speed_f = float(parts[5])
            vL = float(parts[6])
            vR = float(parts[7])
            vset_cmd = float(parts[8])
            vset = float(parts[9])
            outL = float(parts[10])
            outR = float(parts[11])
            invL = float(parts[12]) if len(parts) >= 13 else 0.0
            invR = float(parts[13]) if len(parts) >= 14 else 0.0

        return {
            "ms": ms,
            "profile": profile,
            "mode": mode,
            "phase": phase,
            "dist_m": dist_m,
            "speed_raw": speed_raw,
            "speed_f": speed_f,
            "vL": vL,
            "vR": vR,
            "vset_cmd": vset_cmd,
            "vset": vset,
            "outL_us": outL,
            "outR_us": outR,
            "invL": invL,
            "invR": invR,
        }
    except Exception:
        return None


class TcpTelemetryRx(Node):
    def __init__(self):
        super().__init__("tcp_telemetry_rx")

        self.declare_parameter("bind_ip", "0.0.0.0")
        self.declare_parameter("tcp_port", 9000)

        bind_ip = self.get_parameter("bind_ip").get_parameter_value().string_value
        tcp_port = self.get_parameter("tcp_port").get_parameter_value().integer_value

        # Publishers
        self.pub_raw = self.create_publisher(String, "/acc/telemetry_raw", 10)
        self.pub_dist = self.create_publisher(Float32, "/acc/dist_m", 10)
        self.pub_mode = self.create_publisher(Float32, "/acc/mode", 10)
        self.pub_phase = self.create_publisher(Float32, "/acc/phase", 10)
        self.pub_speed_raw = self.create_publisher(Float32, "/acc/speed_raw", 10)
        self.pub_speed_f = self.create_publisher(Float32, "/acc/speed_f", 10)
        self.pub_vL = self.create_publisher(Float32, "/acc/vL", 10)
        self.pub_vR = self.create_publisher(Float32, "/acc/vR", 10)
        self.pub_vset_cmd = self.create_publisher(Float32, "/acc/vset_cmd", 10)
        self.pub_vset = self.create_publisher(Float32, "/acc/vset", 10)
        self.pub_outL = self.create_publisher(Float32, "/acc/outL_us", 10)
        self.pub_outR = self.create_publisher(Float32, "/acc/outR_us", 10)
        self.pub_invL = self.create_publisher(Float32, "/acc/invL", 10)
        self.pub_invR = self.create_publisher(Float32, "/acc/invR", 10)

        # TCP server
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind((bind_ip, int(tcp_port)))
        self._srv.listen(1)

        self.get_logger().info(f"Listening TCP on {bind_ip}:{tcp_port}")

        th = threading.Thread(target=self._accept_loop, daemon=True)
        th.start()

    def _accept_loop(self):
        while rclpy.ok():
            conn, addr = self._srv.accept()
            self.get_logger().info(f"Client connected: {addr[0]}:{addr[1]}")
            try:
                self._client_loop(conn)
            except Exception as e:
                self.get_logger().warn(f"Client loop error: {e}")
            finally:
                try:
                    conn.close()
                except Exception:
                    pass
                self.get_logger().warn("Client disconnected.")

    def _client_loop(self, conn: socket.socket):
        conn.settimeout(1.0)
        buf = b""
        while rclpy.ok():
            try:
                data = conn.recv(4096)
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    s = line.decode("utf-8", errors="ignore").strip("\r")
                    if not s:
                        continue

                    # Always publish raw
                    m = String()
                    m.data = s
                    self.pub_raw.publish(m)

                    # Parse and publish numeric fields (if parse ok)
                    parsed = _parse_csv(s)
                    if not parsed:
                        continue

                    def pub(p, val: float):
                        msg = Float32()
                        msg.data = float(val)
                        p.publish(msg)

                    pub(self.pub_dist, parsed["dist_m"])
                    pub(self.pub_mode, parsed["mode"])
                    pub(self.pub_phase, parsed["phase"])
                    pub(self.pub_speed_raw, parsed["speed_raw"])
                    pub(self.pub_speed_f, parsed["speed_f"])
                    pub(self.pub_vL, parsed["vL"])
                    pub(self.pub_vR, parsed["vR"])
                    pub(self.pub_vset_cmd, parsed["vset_cmd"])
                    pub(self.pub_vset, parsed["vset"])
                    pub(self.pub_outL, parsed["outL_us"])
                    pub(self.pub_outR, parsed["outR_us"])
                    pub(self.pub_invL, parsed["invL"])
                    pub(self.pub_invR, parsed["invR"])
            except socket.timeout:
                continue


def main():
    rclpy.init()
    node = TcpTelemetryRx()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()


if __name__ == "__main__":
    main()
