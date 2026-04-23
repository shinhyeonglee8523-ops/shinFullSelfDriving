# Artifact Layout Draft

This is the seed for `T006`.

## Canonical Layout

```text
/artifacts/{run_id}/{module}/{version}/
  config/
  metrics/
  models/
  eval/
  manifests/
```

## Required Files Per Run

- `config/config.json`
- `manifests/run_manifest.json`
- `metrics/summary.json`
- `eval/report.json`

## Optional Files Per Module

- `models/model.ckpt`
- `models/export.onnx`
- `metrics/per_route.json`
- `eval/report.md`

## Rules

- `run_id` is the top-level traceability key across all services.
- Each module writes into its own subtree.
- Every artifact directory should be reconstructable from a single manifest.
