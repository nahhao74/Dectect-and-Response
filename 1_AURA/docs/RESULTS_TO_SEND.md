# AURA results to send

After running:

```bash
ros2 run aura_data_acquisition aura_rebuild \
  --campaign-id aura_smoke_01 \
  --profile smoke
```

send these files:

```text
AURA/data/current/reports/data_quality_report.md
AURA/data/current/reports/data_quality_report.json
AURA/data/current/manifests/dataset_manifest.json
AURA/data/current/manifests/raw_manifest.json
```

When `AURA_SMOKE_PASS` is reached, the next step is reviewing rates, usable fractions, Hover/Moving distributions, wind-direction coverage, and whether a full campaign should begin.
