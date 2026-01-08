#!/usr/bin/env python3
"""
TAS Modbus Simulator (RTU + optional TCP)
- State-based simulation: FlowMeter, Tank, Pump/Valve
- Protocol endpoints: Modbus RTU (serial) and Modbus TCP
- Deterministic scenarios and random-noise mode
- CSV + JSON logging
- Configurable register map (holding regs, input regs, coils)
Requires: pymodbus, pyserial
pip install pymodbus pyserial
"""
import time
import threading
import math
import random
import json
import csv
import argparse
from datetime import datetime
# server import compatibility: try the older sync path, then the newer generic server path
try:
    from pymodbus.server.sync import StartSerialServer, StartTcpServer
except Exception:
    try:
        # newer pymodbus versions expose StartSerialServer/StartTcpServer at pymodbus.server
        from pymodbus.server import StartSerialServer, StartTcpServer
    except Exception as exc:
        raise ImportError("Could not import StartSerialServer/StartTcpServer from pymodbus; "
                          "check your pymodbus installation.") from exc
# datastore import compatibility across pymodbus versions
try:
    # preferred / common import
    from pymodbus.datastore import ModbusSequentialDataBlock, ModbusSlaveContext, ModbusServerContext
except Exception:
    # fallback: some pymodbus versions put SequentialDataBlock in .store
    try:
        from pymodbus.datastore.store import ModbusSequentialDataBlock
    except Exception:
        # last-resort: try top-level (may still raise if not present)
        from pymodbus.datastore import ModbusSequentialDataBlock

    # try to find a "slave/context" class under a different name
    ModbusSlaveContext = None
    ModbusServerContext = None
    try:
        from pymodbus.datastore import ModbusSlaveContext as _msc
        ModbusSlaveContext = _msc
    except Exception:
        try:
            # some versions call it ModbusDeviceContext
            from pymodbus.datastore import ModbusDeviceContext as _msc
            ModbusSlaveContext = _msc
        except Exception:
            ModbusSlaveContext = None

    try:
        from pymodbus.datastore import ModbusServerContext as _msctx
        ModbusServerContext = _msctx
    except Exception:
        # older/newer versions might not have ModbusServerContext separately
        # If we couldn't import ModbusServerContext, try to reuse ModbusSlaveContext
        ModbusServerContext = ModbusSlaveContext

    if ModbusSlaveContext is None:
        raise ImportError("Could not import ModbusSlaveContext/ModbusDeviceContext from pymodbus.datastore. "
                          "Please check your pymodbus installation (try pip install 'pymodbus==3.11.4' or 2.5.3).")
# ModbusDeviceIdentification import compatibility
try:
    from pymodbus.device import ModbusDeviceIdentification
except Exception:
    try:
        # some pymodbus builds expose device under server.device
        from pymodbus.server.device import ModbusDeviceIdentification
    except Exception:
        # last-resort fallback: provide a minimal local stub with the attributes we use
        class ModbusDeviceIdentification:
            def __init__(self):
                self.VendorName = ""
                self.ProductCode = ""
                self.ProductName = ""
                self.ModelName = ""
                self.MajorMinorRevision = ""
            def __repr__(self):
                return f"ModbusDeviceIdentification(Vendor={self.VendorName}, Product={self.ProductName})"
# payload compatibility: try to import BinaryPayloadBuilder and Endian, otherwise provide fallbacks
import struct
try:
    from pymodbus.payload import BinaryPayloadBuilder
except Exception:
    BinaryPayloadBuilder = None

try:
    from pymodbus.constants import Endian
except Exception:
    class Endian:
        Big = 'big'
        Little = 'little'

# float -> registers helper that works with or without pymodbus.payload
def float_to_registers(value, byteorder=Endian.Big, wordorder=Endian.Big):
    """
    Return two 16-bit registers representing a 32-bit float.
    - byteorder: Endian.Big or Endian.Little (affects pack endianness)
    - wordorder: Endian.Big => [word0, word1], Endian.Little => [word1, word0]
    """
    # Prefer using BinaryPayloadBuilder if it's available (keeps behavior identical)
    if BinaryPayloadBuilder is not None:
        b = BinaryPayloadBuilder(byteorder=byteorder, wordorder=wordorder)
        b.add_32bit_float(float(value))
        return b.to_registers()
    # Fallback: manual packing
    fmt = '>' if byteorder == Endian.Big else '<'
    packed = struct.pack(fmt + 'f', float(value))  # 4 bytes
    # Interpret as two 16-bit words in the order of the packed bytes
    w0 = (packed[0] << 8) | packed[1]
    w1 = (packed[2] << 8) | packed[3]
    regs = [w0 & 0xFFFF, w1 & 0xFFFF]
    if wordorder != Endian.Big:
        regs = [regs[1], regs[0]]
    return regs

# Ensure write_float_to_hr uses the compatibility helper (replace earlier definition)
def write_float_to_hr(context, unit, addr, value):
    regs = float_to_registers(value)
    context[unit].setValues(3, addr, regs)  # 3 = holding registers


# -----------------------
# CONFIG (edit or load JSON)
# -----------------------
DEFAULT_CONFIG = {
    "slave_id": 1,
    "update_interval_s": 1.0,
    "serial": {
        "port": "/tmp/ttyV0",
        "baudrate": 19200,
        "parity": "N",
        "stopbits": 1,
        "bytesize": 8
    },
    "tcp": {
        "host": "0.0.0.0",
        "port": 5020
    },
    "log_csv": "tas_simulator_log.csv",
    "log_json": "tas_simulator_events.json",
    "deterministic": True,
    "seed": 12345,
    "register_map": {
        "hr_temp": 0,      # HR 0-1: temperature (float)
        "hr_pressure": 2,  # HR 2-3: pressure (float)
        "hr_flow": 4,      # HR 4-5: flow (float)
        "hr_tank_level": 8,# HR 8-9: tank level (float)
        "hr_counter": 6    # HR 6: counter (uint16)
    }
}

# -----------------------
# DEVICE MODELS
# -----------------------
class FlowMeter:
    def __init__(self, base_flow=50.0):
        self.base_flow = base_flow
        self.current_flow = base_flow

    def step(self, t, pump_on=1, valve_open=1, noise=0.0):
        # pump_on and valve_open are 0..1 (fraction)
        drive = pump_on * valve_open
        dynamic = 10.0 * (0.5 + 0.5 * math.sin(2*math.pi*(0.02*t)))  # cyclic
        flow = self.base_flow * drive + dynamic * drive
        flow += random.uniform(-noise, noise)
        self.current_flow = max(0.0, flow)
        return self.current_flow

class Tank:
    def __init__(self, capacity=1000.0, initial_level=500.0):
        self.capacity = capacity
        self.level = initial_level

    def step(self, inflow_lpm, outflow_lpm, dt_min):
        # inflow and outflow in L/min, dt_min in minutes
        delta = (inflow_lpm - outflow_lpm) * dt_min
        self.level = max(0.0, min(self.capacity, self.level + delta))
        return self.level

class PumpValve:
    def __init__(self):
        self.pump_on = 1      # 0/1
        self.valve_open = 1.0 # 0.0..1.0
        self.failure = False
        self.alarm_latch = False

    def step(self, t, deterministic_event=None):
        # deterministic_event: dict with time->action for test scenarios
        if deterministic_event:
            ev = deterministic_event.get(int(t), {})
            # ev may contain {"pump_on":0,"valve_open":0.2,"failure":True}
            for k,v in ev.items():
                setattr(self, k, v)
        # simple failure behavior
        if self.failure:
            self.pump_on = 0
            self.alarm_latch = True
        return self.pump_on, self.valve_open

# -----------------------
# MODBUS helpers
# -----------------------
def float_to_registers(value, byteorder=Endian.Big, wordorder=Endian.Big):
    b = BinaryPayloadBuilder(byteorder=byteorder, wordorder=wordorder)
    b.add_32bit_float(float(value))
    return b.to_registers()

def write_float_to_hr(context, unit, addr, value):
    regs = float_to_registers(value)
    context[unit].setValues(3, addr, regs)  # 3 = holding registers

# -----------------------
# LOGGING
# -----------------------
def append_csv_row(csvfile, row):
    first = False
    try:
        with open(csvfile, "r"):
            pass
    except FileNotFoundError:
        first = True
    with open(csvfile, "a", newline="") as f:
        w = csv.writer(f)
        if first:
            w.writerow(["timestamp","sim_time_s","temp_C","pressure_bar","flow_LPM","tank_L","pump_on","valve_open","alarm","counter"])
        w.writerow(row)

def append_json_event(jfile, event):
    try:
        with open(jfile, "r") as f:
            doc = json.load(f)
    except FileNotFoundError:
        doc = []
    doc.append(event)
    with open(jfile, "w") as f:
        json.dump(doc, f, indent=2)

# -----------------------
# SIMULATOR: orchestrates models and writes registers
# -----------------------
class TasModbusSimulator:
    def __init__(self, config):
        self.cfg = config
        self.slave_id = config["slave_id"]
        # datastore size
              # datastore size
        h_regs = [0] * 200
        i_regs = [0] * 200
        coils  = [False] * 200
        d_inputs = [False] * 200

        # Create Modbus slave/device context in a way that's compatible across pymodbus versions.
        # Some versions accept zero_mode keyword, others do not.
        try:
            # Preferred: try with zero_mode (many examples use this)
            self.store = ModbusSlaveContext(
                di=ModbusSequentialDataBlock(0, d_inputs),
                co=ModbusSequentialDataBlock(0, coils),
                hr=ModbusSequentialDataBlock(0, h_regs),
                ir=ModbusSequentialDataBlock(0, i_regs),
                zero_mode=True
            )
        except TypeError:
            # Fallback: try without zero_mode
            try:
                self.store = ModbusSlaveContext(
                    di=ModbusSequentialDataBlock(0, d_inputs),
                    co=ModbusSequentialDataBlock(0, coils),
                    hr=ModbusSequentialDataBlock(0, h_regs),
                    ir=ModbusSequentialDataBlock(0, i_regs)
                )
            except Exception:
                # Some pymodbus variants use ModbusDeviceContext name instead
                try:
                    from pymodbus.datastore import ModbusDeviceContext
                    self.store = ModbusDeviceContext(
                        di=ModbusSequentialDataBlock(0, d_inputs),
                        co=ModbusSequentialDataBlock(0, coils),
                        hr=ModbusSequentialDataBlock(0, h_regs),
                        ir=ModbusSequentialDataBlock(0, i_regs)
                    )
                except Exception as e:
                    # If we reach here, raise a clear error containing the original issue
                    raise RuntimeError(
                        "Failed to create Modbus slave/device context. "
                        "Your pymodbus installation appears to have an incompatible API. "
                        "Try installing a compatible pymodbus version: "
                        "pip install 'pymodbus==3.11.4' "
                        "or let me know the full traceback."
                    ) from e

        # Create the server context (also tolerant to slight API differences)
        try:
            self.context = ModbusServerContext(slaves={self.slave_id: self.store}, single=False)
        except TypeError:
            # some older versions accept a single context as the only arg
            try:
                self.context = ModbusServerContext(self.store)
            except Exception as e:
                raise RuntimeError("Failed to create ModbusServerContext; pymodbus API is incompatible.") from e

        self.ident = ModbusDeviceIdentification()
        self.ident.VendorName = 'TAS-SIM'
        self.ident.ProductCode = 'TAS'
        self.ident.ProductName = 'TAS Modbus Simulator'
        self.ident.MajorMinorRevision = '1.0'
        # device models
        self.flow = FlowMeter(base_flow=DEFAULT_CONFIG["register_map"].get("base_flow", 50.0))
        self.tank = Tank(capacity=1000.0, initial_level=500.0)
        self.pv = PumpValve()
        # test sequence (deterministic) map: second->actions
        self.sequence = {}
        self.counter = 0
        self.start_time = time.time()
        self.lock = threading.Lock()

    def load_sequence(self, seq):
        # seq is dict {second:int: {action:val}}
        self.sequence = seq or {}

    def step_and_publish(self, t):
        # t = seconds since start
        # allow sequence to override pump/valve
        with self.lock:
            pump_on, valve_open = self.pv.step(t, deterministic_event=self.sequence)
            noise = 0.2 if not self.cfg.get("deterministic", False) else 0.0
            temp = 25.0 + 5.0 * math.sin(2*math.pi*(0.01*t)) + random.uniform(-noise, noise)
            pressure = 1.0 + 0.1 * math.sin(2*math.pi*(0.005*t + 0.2)) + random.uniform(-noise/10, noise/10)
            flow = self.flow.step(t, pump_on=pump_on, valve_open=valve_open, noise=noise*2.0)
            # tank step: assume outflow = 0.0 when pump OFF, else some outflow equal to flow
            outflow = flow if pump_on else 0.0
            dt_min = self.cfg["update_interval_s"] / 60.0
            tank_level = self.tank.step(inflow_lpm=flow, outflow_lpm=outflow, dt_min=dt_min)

            # publish to registers
            rm = self.cfg["register_map"]
            write_float_to_hr(self.context, self.slave_id, rm["hr_temp"], temp)
            write_float_to_hr(self.context, self.slave_id, rm["hr_pressure"], pressure)
            write_float_to_hr(self.context, self.slave_id, rm["hr_flow"], flow)
            write_float_to_hr(self.context, self.slave_id, rm["hr_tank_level"], tank_level)
            # counter into HR6
            self.counter += 1
            self.context[self.slave_id].setValues(3, rm["hr_counter"], [self.counter & 0xFFFF])
            # coil 0: alarm (pump failure or tank full >95%)
            alarm = self.pv.alarm_latch or (tank_level >= 0.95 * self.tank.capacity)
            self.context[self.slave_id].setValues(1, 0, [bool(not alarm)])  # coil 0 = status ok (True=OK)
            # input register example: temp*100
            self.context[self.slave_id].setValues(4, 0, [int(temp*100) & 0xFFFF])

            # logging
            ts = datetime.utcnow().isoformat() + "Z"
            row = [ts, round(t,2), round(temp,3), round(pressure,4), round(flow,3), round(tank_level,2), int(pump_on), round(valve_open,2), int(alarm), self.counter]
            append_csv_row(self.cfg["log_csv"], row)
            append_json_event(self.cfg["log_json"], {"timestamp":ts,"sim_time":round(t,2),"temp":round(temp,3),"pressure":round(pressure,4),"flow":round(flow,3),"tank":round(tank_level,2),"pump_on":pump_on,"valve_open":valve_open,"alarm":bool(alarm),"counter":self.counter})
            return row

    def generator_thread(self, stop_event):
        t0 = self.start_time
        interval = self.cfg["update_interval_s"]
        while not stop_event.is_set():
            t = time.time() - t0
            self.step_and_publish(t)
            time.sleep(interval)

    # start server helpers
    def start_rtu(self):
        serial_cfg = self.cfg["serial"]
        print("Starting RTU simulator on", serial_cfg["port"])
        stop_event = threading.Event()
        thr = threading.Thread(target=self.generator_thread, args=(stop_event,), daemon=True)
        thr.start()
        StartSerialServer(context=self.context, identity=self.ident,
                          port=serial_cfg["port"], timeout=1,
                          framer=None, baudrate=serial_cfg["baudrate"],
                          parity=serial_cfg["parity"],
                          stopbits=serial_cfg["stopbits"], bytesize=serial_cfg["bytesize"])

    def start_tcp(self):
        tcp_cfg = self.cfg["tcp"]
        print("Starting TCP simulator on", (tcp_cfg["host"], tcp_cfg["port"]))
        stop_event = threading.Event()
        thr = threading.Thread(target=self.generator_thread, args=(stop_event,), daemon=True)
        thr.start()
        StartTcpServer(self.context, identity=self.ident, address=(tcp_cfg["host"], tcp_cfg["port"]))

# -----------------------
# CLI & run
# -----------------------
def parse_args():
    p = argparse.ArgumentParser(description="TAS Modbus RTU/TCP Simulator")
    p.add_argument("--config", "-c", help="path to JSON config to override defaults")
    p.add_argument("--rtu", action="store_true", help="run as Modbus RTU (serial)")
    p.add_argument("--tcp", action="store_true", help="run as Modbus TCP (network)")
    p.add_argument("--serial-port", help="serial port (overrides config)")
    p.add_argument("--deterministic", action="store_true", help="force deterministic mode")
    p.add_argument("--seed", type=int, help="RNG seed override")
    p.add_argument("--scenario", help="path to JSON scenario file (second->actions mapping)")
    return p.parse_args()

def main():
    args = parse_args()
    cfg = DEFAULT_CONFIG.copy()
    if args.config:
        with open(args.config, "r") as f:
            user_cfg = json.load(f)
        cfg.update(user_cfg)
    if args.serial_port:
        cfg["serial"]["port"] = args.serial_port
    if args.seed is not None:
        cfg["seed"] = args.seed
    if args.deterministic:
        cfg["deterministic"] = True
    random.seed(cfg.get("seed", None))
    sim = TasModbusSimulator(cfg)
    if args.scenario:
        with open(args.scenario, "r") as f:
            seq = json.load(f)
        # expect {"10": {"pump_on":0}, "30": {"valve_open":0.2}} (keys are seconds)
        # convert keys to ints
        converted = {int(k): v for k,v in seq.items()}
        sim.load_sequence(converted)
    # choose mode
    if args.tcp:
        sim.start_tcp()
    else:
        # default RTU if not tcp
        sim.start_rtu()

if __name__ == "__main__":
    main()
