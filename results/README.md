# Experiment artifact policy

Generated trials are ignored by Git because formal runs are larger than source
artifacts. Every retained batch must contain its `manifest.json`, `summary.json`,
`summary.csv`, per-trial `result.json`, actual trial configuration, controller
events, independent truth log, and process logs.

Before deleting a local batch, archive it outside the virtual machine together
with a SHA-256 manifest:

```bash
find results/stage7/batches/<batch-id> -type f -print0 \
  | sort -z | xargs -0 sha256sum \
  > results/stage7/batches/<batch-id>.sha256
tar -caf <batch-id>.tar.zst results/stage7/batches/<batch-id> \
  results/stage7/batches/<batch-id>.sha256
```

At least two copies should exist before local cleanup. A formal batch is not
complete merely because its algorithms succeeded: all planned trials must have
a terminal, replayable outcome, including timeouts and algorithm failures.

## Stage 8 delivery

Keep the Stage 7 freeze directory and batch with the corresponding Stage 8
bundle. In the main workspace the active batch and freeze paths are symbolic
links. Archive the actual directories from the frozen working tree. An archive
of the links alone would omit the experiment data.

Run the following checks from the project root, replacing `release-check-01`
with `formal-01` for the completed formal release.

```bash
(cd results/stage7 && sha256sum --check --quiet ../stage8/release-check-01/inputs.sha256)
(cd results/stage8/release-check-01 && sha256sum --check --quiet SHA256SUMS)
```

The first list covers frozen assets and the evidence used for scoring. Preserve
all attempts and process logs as well. The second covers the generated tables,
figures, reports, verification metadata and analysis source code. See the
[delivery instructions](../README.md#阶段-8-分析与交付) for reproduction.
