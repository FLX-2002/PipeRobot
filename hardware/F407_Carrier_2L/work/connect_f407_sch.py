import json
import os
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "2a16fe31-00e9-4894-8974-cd465f302c40"
P1 = "3fbf7a910a2428c3"
P2 = "702a2bba3ea21740"
WORK_DIR = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def run_cli(args, allow_fail=False):
    cmd = [EXE] + args
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if res.returncode != 0 and not allow_fail:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def c(pin, kind, net):
    return {"pin": pin, "kind": kind, "net": net}


def build_p1():
    conns = []
    # Core board 4x29P headers
    mcu_used = {
        "H_A1": {
            "1": ("ground", "GND"),
            "2": ("ground", "GND"),
            "3": ("net_port_bi", "ENC_B"),
            "8": ("net_port_bi", "ENC_I"),
            "9": ("net_port_bi", "HALL3_A"),
            "10": ("net_port_bi", "HALL2_B"),
            "11": ("net_port_bi", "PWM_W_C"),
            "16": ("net_port_bi", "HALL1_A"),
            "20": ("net_port_bi", "CS2_C"),
            "22": ("net_port_bi", "PWM_W_D"),
            "24": ("net_port_bi", "CS3_B"),
            "25": ("net_port_bi", "CS1_B"),
            "28": ("net_port_bi", "CS2_A"),
        },
        "H_A2": {
            "1": ("ground", "GND"),
            "2": ("ground", "GND"),
            "3": ("net_port_bi", "ENC_A"),
            "9": ("net_port_bi", "HALL1_B"),
            "12": ("net_port_bi", "PWM_W_A"),
            "13": ("net_port_bi", "PWM_V_A"),
            "14": ("net_port_bi", "PWM_U_A"),
            "16": ("net_port_bi", "HALL2_A"),
            "20": ("net_port_bi", "CS3_C"),
            "21": ("net_port_bi", "CS1_C"),
            "25": ("net_port_bi", "CS2_B"),
            "28": ("net_port_bi", "CS1_A"),
            "29": ("net_port_bi", "CS3_A"),
        },
        "H_B1": {
            "1": ("power", "+5V_MCU"),
            "2": ("power", "+3V3"),
            "4": ("net_port_bi", "HALL1_C"),
            "5": ("net_port_bi", "HALL3_C"),
            "6": ("net_port_bi", "PWM_V_B"),
            "8": ("net_port_bi", "UART1_TX"),
            "11": ("net_label", "CAN1_RX"),
            "17": ("net_port_bi", "PWM_V_C"),
            "18": ("net_port_bi", "PWM_V_D"),
            "21": ("net_port_bi", "EN_A"),
            "23": ("net_port_bi", "EN_C"),
            "28": ("net_port_bi", "CS1_D"),
            "29": ("net_port_bi", "CS3_D"),
        },
        "H_B2": {
            "1": ("power", "+5V_MCU"),
            "2": ("power", "+3V3"),
            "4": ("net_port_bi", "HALL3_B"),
            "5": ("net_port_bi", "HALL2_C"),
            "6": ("net_port_bi", "PWM_U_B"),
            "7": ("net_port_bi", "PWM_W_B"),
            "8": ("net_port_bi", "UART1_RX"),
            "11": ("net_label", "CAN1_TX"),
            "17": ("net_port_bi", "PWM_U_D"),
            "20": ("net_port_bi", "EN_B"),
            "23": ("net_port_bi", "EN_D"),
            "25": ("net_port_bi", "PWM_U_C"),
            "28": ("net_port_bi", "CS2_D"),
            "29": ("net_label", "VM_SENSE"),
        },
    }
    ncs = []
    for hdr, pmap in mcu_used.items():
        unused = []
        for p in range(1, 30):
            ps = str(p)
            if ps in pmap:
                kind, net = pmap[ps]
                conns.append(c(f"{hdr}:{ps}", kind, net))
            else:
                unused.append(ps)
        ncs.append((hdr, ",".join(unused)))

    # Power input & sense
    conns += [
        c("J_PWR_IN:1", "net_label", "VM_RAW"),
        c("J_PWR_IN:2", "ground", "GND"),
        c("J_PWR_IN:3", "ground", "GND"),
        c("J_PWR_IN:4", "ground", "GND"),
        c("F1:1", "net_label", "VM_RAW"),
        c("F1:2", "power", "VM_24V"),
        c("R_VS1:1", "power", "VM_24V"),
        c("R_VS1:2", "net_label", "VM_SENSE"),
        c("R_VS2:1", "net_label", "VM_SENSE"),
        c("R_VS2:2", "ground", "GND"),
        c("C_VS:1", "net_label", "VM_SENSE"),
        c("C_VS:2", "ground", "GND"),
    ]

    # 24V -> 5V Sync Buck + SS34
    conns += [
        c("C_BUCK_IN1:1", "power", "VM_24V"),
        c("C_BUCK_IN1:2", "ground", "GND"),
        c("C_BUCK_IN2:1", "power", "VM_24V"),
        c("C_BUCK_IN2:2", "ground", "GND"),
        c("C_BUCK_IN3:1", "power", "VM_24V"),
        c("C_BUCK_IN3:2", "ground", "GND"),
        c("R_EN:1", "power", "VM_24V"),
        c("R_EN:2", "net_label", "BUCK_EN"),
        c("U_BUCK:1", "net_label", "BUCK_BOOT"),
        c("U_BUCK:3", "net_label", "BUCK_EN"),
        c("U_BUCK:4", "net_label", "BUCK_RT"),
        c("U_BUCK:2", "power", "VM_24V"),
        c("U_BUCK:5", "net_label", "BUCK_FB"),
        c("U_BUCK:6", "net_label", "BUCK_COMP"),
        c("U_BUCK:8", "net_label", "BUCK_SW"),
        c("U_BUCK:7", "ground", "GND"),
        c("U_BUCK:9", "ground", "GND"),
        c("C_BOOT:1", "net_label", "BUCK_BOOT"),
        c("C_BOOT:2", "net_label", "BUCK_SW"),
        c("R_RT:1", "net_label", "BUCK_RT"),
        c("R_RT:2", "ground", "GND"),
        c("R_COMP:1", "net_label", "BUCK_COMP"),
        c("R_COMP:2", "net_label", "BUCK_COMP_RC"),
        c("C_COMP:1", "net_label", "BUCK_COMP_RC"),
        c("C_COMP:2", "ground", "GND"),
        c("C_HF:1", "net_label", "BUCK_COMP"),
        c("C_HF:2", "ground", "GND"),
        c("L_BUCK:1", "net_label", "BUCK_SW"),
        c("L_BUCK:2", "power", "+5V"),
        c("C_BUCK_OUT1:1", "power", "+5V"),
        c("C_BUCK_OUT1:2", "ground", "GND"),
        c("C_BUCK_OUT2:1", "power", "+5V"),
        c("C_BUCK_OUT2:2", "ground", "GND"),
        c("C_BUCK_OUT3:1", "power", "+5V"),
        c("C_BUCK_OUT3:2", "ground", "GND"),
        c("R_FB1:1", "power", "+5V"),
        c("R_FB1:2", "net_label", "BUCK_FB"),
        c("R_FB2:1", "net_label", "BUCK_FB"),
        c("R_FB2:2", "ground", "GND"),
        c("D_OR:2", "power", "+5V"),
        c("D_OR:1", "power", "+5V_MCU"),
        c("C_5V_MCU:1", "power", "+5V_MCU"),
        c("C_5V_MCU:2", "ground", "GND"),
    ]

    # CAN1 & USART1
    conns += [
        c("C_CAN:1", "power", "+3V3"),
        c("C_CAN:2", "ground", "GND"),
        c("U_CAN:1", "net_label", "CAN1_TX"),
        c("U_CAN:4", "net_label", "CAN1_RX"),
        c("U_CAN:2", "ground", "GND"),
        c("U_CAN:3", "power", "+3V3"),
        c("U_CAN:6", "net_label", "CANL"),
        c("U_CAN:7", "net_label", "CANH"),
        c("U_CAN:8", "ground", "GND"),
        c("JP_CAN:1", "net_label", "CANH"),
        c("JP_CAN:2", "net_label", "CAN_TERM_SW"),
        c("R_CAN_TERM:1", "net_label", "CAN_TERM_SW"),
        c("R_CAN_TERM:2", "net_label", "CANL"),
        c("J_CAN:1", "power", "+3V3"),
        c("J_CAN:2", "net_label", "CANH"),
        c("J_CAN:3", "net_label", "CANL"),
        c("J_CAN:4", "ground", "GND"),
        c("J_UART:1", "power", "+3V3"),
        c("J_UART:2", "net_port_bi", "UART1_TX"),
        c("J_UART:3", "net_port_bi", "UART1_RX"),
        c("J_UART:4", "ground", "GND"),
    ]
    ncs.append(("U_CAN", "5"))
    return {"connections": conns}, ncs


def build_p2():
    conns = []
    ncs = []
    for ch in ("A", "B", "C", "D"):
        conns += [
            c(f"J_DRV_{ch}:1", "ground", "GND"),
            c(f"J_DRV_{ch}:3", "net_port_bi", f"EN_{ch}"),
            c(f"J_DRV_{ch}:4", "net_label", f"CS3_{ch}_RAW"),
            c(f"J_DRV_{ch}:5", "net_port_bi", f"PWM_W_{ch}"),
            c(f"J_DRV_{ch}:6", "net_label", f"CS2_{ch}_RAW"),
            c(f"J_DRV_{ch}:7", "net_port_bi", f"PWM_V_{ch}"),
            c(f"J_DRV_{ch}:8", "net_label", f"CS1_{ch}_RAW"),
            c(f"J_DRV_{ch}:9", "net_port_bi", f"PWM_U_{ch}"),
            c(f"J_PWR_{ch}:1", "power", "VM_24V"),
            c(f"J_PWR_{ch}:2", "ground", "GND"),
            c(f"C_DRV_{ch}:1", "power", "VM_24V"),
            c(f"C_DRV_{ch}:2", "ground", "GND"),
        ]
        ncs.append((f"J_DRV_{ch}", "2,10"))
        for i in (1, 2, 3):
            conns += [
                c(f"R_CS{i}_{ch}:1", "net_label", f"CS{i}_{ch}_RAW"),
                c(f"R_CS{i}_{ch}:2", "net_port_bi", f"CS{i}_{ch}"),
                c(f"C_CS{i}_{ch}:1", "net_port_bi", f"CS{i}_{ch}"),
                c(f"C_CS{i}_{ch}:2", "ground", "GND"),
            ]

    for ch in ("A", "B", "C"):
        conns += [
            c(f"J_HALL_{ch}:1", "power", "+3V3"),
            c(f"J_HALL_{ch}:2", "ground", "GND"),
            c(f"J_HALL_{ch}:3", "net_port_bi", f"HALL1_{ch}"),
            c(f"J_HALL_{ch}:4", "net_port_bi", f"HALL2_{ch}"),
            c(f"J_HALL_{ch}:5", "net_port_bi", f"HALL3_{ch}"),
        ]
        for i in (1, 2, 3):
            conns += [
                c(f"R_PU{i}_{ch}:1", "power", "+3V3"),
                c(f"R_PU{i}_{ch}:2", "net_port_bi", f"HALL{i}_{ch}"),
            ]

    # Encoder D (M24-1024) + AM26LV32CD
    conns += [
        c("J_ENC_D:2", "power", "+5V"),
        c("J_ENC_D:3", "ground", "GND"),
        c("J_ENC_D:5", "net_label", "ENC_A_N"),
        c("J_ENC_D:6", "net_label", "ENC_A_P"),
        c("J_ENC_D:7", "net_label", "ENC_B_N"),
        c("J_ENC_D:8", "net_label", "ENC_B_P"),
        c("J_ENC_D:9", "net_label", "ENC_I_N"),
        c("J_ENC_D:10", "net_label", "ENC_I_P"),
        c("R_ENC_A:1", "net_label", "ENC_A_P"),
        c("R_ENC_A:2", "net_label", "ENC_A_N"),
        c("R_ENC_B:1", "net_label", "ENC_B_P"),
        c("R_ENC_B:2", "net_label", "ENC_B_N"),
        c("R_ENC_I:1", "net_label", "ENC_I_P"),
        c("R_ENC_I:2", "net_label", "ENC_I_N"),
        c("U_ENC:1", "net_label", "ENC_A_N"),
        c("U_ENC:2", "net_label", "ENC_A_P"),
        c("U_ENC:3", "net_port_bi", "ENC_A"),
        c("U_ENC:4", "power", "+3V3"),
        c("U_ENC:5", "net_port_bi", "ENC_B"),
        c("U_ENC:6", "net_label", "ENC_B_P"),
        c("U_ENC:7", "net_label", "ENC_B_N"),
        c("U_ENC:8", "ground", "GND"),
        c("U_ENC:9", "net_label", "ENC_I_N"),
        c("U_ENC:10", "net_label", "ENC_I_P"),
        c("U_ENC:11", "net_port_bi", "ENC_I"),
        c("U_ENC:12", "ground", "GND"),
        c("U_ENC:14", "power", "+3V3"),
        c("U_ENC:15", "ground", "GND"),
        c("U_ENC:16", "power", "+3V3"),
        c("C_ENC:1", "power", "+3V3"),
        c("C_ENC:2", "ground", "GND"),
    ]
    ncs.append(("J_ENC_D", "1,4"))
    ncs.append(("U_ENC", "13"))
    return {"connections": conns}, ncs


def apply_page(doc, name, spec, ncs):
    spec_path = os.path.join(WORK_DIR, f"{name}_connect.json")
    with open(spec_path, "w", encoding="utf-8") as f:
        json.dump(spec, f, ensure_ascii=False, indent=2)
    print(f"=== Applying {name}: {len(spec['connections'])} connections ===", flush=True)
    _, out, err = run_cli(["sch", "autoconnect", "--window", WIN, "--doc", doc, "--spec", spec_path])
    print(out.strip(), flush=True)
    if err.strip():
        print("WARN/ERR:", err.strip(), flush=True)

    for ref, pins_str in ncs:
        run_cli(["sch", "no-connect", "--window", WIN, "--doc", doc, "--designator", ref, "--pin", pins_str])
        print(f"  NC {ref}: {pins_str}", flush=True)

    tb = json.dumps(
        {
            "Name": {"value": name, "showTitle": False, "showValue": True},
            "Drawed": {"value": "PipeRobot", "showTitle": False, "showValue": True},
            "Description": {"value": "PipeRobot_F407_Carrier_2L", "showTitle": False, "showValue": True},
        },
        ensure_ascii=False,
    )
    run_cli(["sch", "titleblock", "--window", WIN, "--doc", doc, "--data", tb])
    run_cli(["sch", "save", "--window", WIN, "--doc", doc])


def main():
    p1_spec, p1_ncs = build_p1()
    p2_spec, p2_ncs = build_p2()
    apply_page(P1, "P1_MCU_Power_Comms", p1_spec, p1_ncs)
    apply_page(P2, "P2_Motors_Sensors", p2_spec, p2_ncs)

    for label, doc in [("P1", P1), ("P2", P2)]:
        _, out, err = run_cli(["sch", "check", "--window", WIN, "--doc", doc], allow_fail=True)
        print(f"\n=== sch check {label} ===\n{out.strip()}\n{err.strip()}", flush=True)

    _, out, err = run_cli(["sch", "drc", "--window", WIN, "--doc", P1], allow_fail=True)
    print(f"\n=== sch drc ===\n{out.strip()}\n{err.strip()}", flush=True)

    _, out, err = run_cli(["sch", "nets", "--window", WIN, "--doc", P1], allow_fail=True)
    print(f"\n=== sch nets ===\n{out.strip()}\n{err.strip()}", flush=True)


if __name__ == "__main__":
    main()
