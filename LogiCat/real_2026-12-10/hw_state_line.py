import sys, yaml
d = yaml.safe_load("\n".join(l for l in sys.stdin.read().split("---")[0].splitlines() if not l.startswith("\t"))) or {}
names = {0: "IDLE", 1: "RUN", 2: "FAULT"}
f = [(x.get("code"), x.get("detail", "")) for x in (d.get("faults") or [])]
print(f"   /hw/state {names.get(d.get('state'), d.get('state'))}  고장 {f}  경고 {d.get('warnings')}  배터리 {d.get('battery_voltage', 0):.2f} V")
