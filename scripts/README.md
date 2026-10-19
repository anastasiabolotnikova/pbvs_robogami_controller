# Payload estimate

The arm's max payload at the cup can be estimated from the poses the controller actually goes
through. [record_pbvs_run.sh](record_pbvs_run.sh) runs the controller headless next to the Vicon simulator and
logs it (your mc_rtc configs are untouched: it writes a temporary global config plus an overlay
that makes the FSM transitions automatic). [estimate_payload.py](estimate_payload.py) then rebuilds every
logged pose from the robogami URDFs and computes each motor's static holding torque through the
closed chains, with everything stacked above it and the payload at the cup:

```
./record_pbvs_run.sh /tmp/pbvs_run 60
python3 estimate_payload.py /tmp/pbvs_run/logs/pbvs-PBVSRobogamiController-latest.bin
```

Both accept an extra robot module path (e.g. `mc_robogami/build/src`) to use a not yet installed
mc_robogami. Results for the default big-medium-small arm over a 60s run (±40° torso roll, ±20°
pitch), payload including the 0.2kg cup:

| Torque limit | StretchOut | TorsoTiltPBVS worst | TorsoTiltPBVS median |
| --- | --- | --- | --- |
| 100% of stall | 0.93 kg | 0.97 kg | 1.19 kg |
| 50% of stall | 0.36 kg | 0.39 kg | 0.51 kg |

The limiting motor is always `l1` of the big (base) or medium module; the small module stays
well below its limits. Statics only: motor dynamics, structural strength and hinge friction are
not modeled.

With a different `numModules`, pass the matching module variants to `estimate_payload.py`
(`--modules`, base to tip, e.g. `robogami_big robogami_small` for 2 modules), and point
`simulate_vicon_publisher.py`'s `--ee-tf-frame` at the last module's `endEffector`.
