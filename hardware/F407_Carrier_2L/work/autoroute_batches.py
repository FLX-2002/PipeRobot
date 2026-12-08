import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
PCB = "86cbf146df172191"

BATCHES = [
    ("B1_PowerComms", [
        "BUCK_COMP", "BUCK_COMP_RC", "BUCK_EN", "BUCK_FB", "BUCK_RT",
        "VM_24V", "VM_SENSE", "+5V", "+3V3",
        "UART1_TX", "UART1_RX", "CAN1_TX", "CAN1_RX", "CANH", "CANL", "CAN_TERM_SW",
    ]),
    ("B2_EncHall", [
        "ENC_A_P", "ENC_A_N", "ENC_B_P", "ENC_B_N", "ENC_I_P", "ENC_I_N",
        "ENC_A", "ENC_B", "ENC_I",
        "HALL1_A", "HALL2_A", "HALL3_A", "HALL1_B", "HALL2_B", "HALL3_B", "HALL1_C", "HALL2_C", "HALL3_C",
    ]),
    ("B3_DrvAB", [
        "PWM_U_A", "PWM_V_A", "PWM_W_A", "EN_A", "CS1_A_RAW", "CS2_A_RAW", "CS3_A_RAW", "CS1_A", "CS2_A", "CS3_A",
        "PWM_U_B", "PWM_V_B", "PWM_W_B", "EN_B", "CS1_B_RAW", "CS2_B_RAW", "CS3_B_RAW", "CS1_B", "CS2_B", "CS3_B",
    ]),
    ("B4_DrvCD", [
        "PWM_U_C", "PWM_V_C", "PWM_W_C", "EN_C", "CS1_C_RAW", "CS2_C_RAW", "CS3_C_RAW", "CS1_C", "CS2_C", "CS3_C",
        "PWM_U_D", "PWM_V_D", "PWM_W_D", "EN_D", "CS1_D_RAW", "CS2_D_RAW", "CS3_D_RAW", "CS1_D", "CS2_D", "CS3_D",
    ]),
]


def run_cli(args, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", PCB]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        return res.returncode, res.stdout, res.stderr
    return res.returncode, res.stdout, res.stderr


def route_nets(label, nets, timeout_s=90):
    csv = ",".join(nets)
    print(f"\n=== {label} ({len(nets)} nets): {csv} ===", flush=True)
    rc, out, err = run_cli(["pcb", "autoroute", "--layers", "1,2", "--optimize", "faster", "--timeout", f"{timeout_s}s", "--net", csv], check=False)
    if rc == 0:
        print(f"  OK: {label} committed!", flush=True)
        run_cli(["pcb", "save"])
        return []
    print(f"  TIMEOUT/FAIL ({label}, rc={rc}); reloading...", flush=True)
    run_cli(["doc", "reload"], check=False)
    if len(nets) == 1:
        print(f"  STUBBORN SINGLE NET: {nets[0]}", flush=True)
        return nets
    mid = len(nets) // 2
    failed = []
    failed += route_nets(f"{label}_L", nets[:mid], timeout_s=60)
    failed += route_nets(f"{label}_R", nets[mid:], timeout_s=60)
    return failed


def main():
    all_failed = []
    for label, nets in BATCHES:
        all_failed += route_nets(label, nets, timeout_s=90)
    run_cli(["pcb", "save"])
    run_cli(["doc", "reload"])
    print("\n====================================")
    print("Unrouted / failed nets:", all_failed)
    _, tout, _ = run_cli(["pcb", "track-list"])
    _, vout, _ = run_cli(["pcb", "via-list"])
    print("Total tracks:", json.loads(tout)["result"]["count"], "Total vias:", json.loads(vout)["result"]["count"])


if __name__ == "__main__":
    main()
