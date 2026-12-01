# Contract: local dmp cache (F1)

- **Enable / default / disable**: env var `AUTOC_DMP_CACHE`, read once per process in `src/util/s3_run_selector.cc`.
  - Unset ⇒ defaults to `/tmp/autoc-dmp-cache` (auto-created via `create_directories`, matching `/tmp/crrcsim` so it naturally cleans on reboot), logging `"dmp cache: /tmp/autoc-dmp-cache (default)"` once on stderr.
  - `AUTOC_DMP_CACHE=<dir>` ⇒ uses `<dir>` (auto-created), logging `"dmp cache: <dir>"` once on stderr.
  - `AUTOC_DMP_CACHE` set to `""`, `0`, `off`, `false`, or `none` (case-insensitive) ⇒ explicitly disabled, logging `"dmp cache: disabled (AUTOC_DMP_CACHE=<val>)"` once on stderr and bypassing the cache.
- **Layout**: `<dir>/<bucket>/<key>`, where `<key>` is the S3 key (e.g. `autoc-…/gen9200.dmp.zst`). Bytes are the **compressed**
  object, exactly as stored in S3.
- **Write-through** (`s3PutDmpBlob`): after the S3 put succeeds, write `<path>.tmp.<pid>` then `rename` to `<path>`. A failure to
  write the cache after a successful put ⇒ **fail loud** with the path (the run must not silently lose its cache).
- **Read-through & fail-fast S3 egress guard** (`s3GetDmpBlob` / `dmpFetchBlobCached`):
  - **Cache hit** (when enabled) ⇒ read and inflate with zero S3 calls (succeeds regardless of S3 fetch permission); an inflate failure ⇒ **fail loud** with the path (no silent re-fetch).
  - **Fail-fast default (`allowS3Fetch = false`)**: on a cache miss (or whenever the local cache is explicitly disabled via `AUTOC_DMP_CACHE=off`/etc.), readers **refuse to issue an AWS S3 GET** and throw `autoc::DmpCacheMissError` (subclass of `std::runtime_error`) naming the missing local cache path (when enabled), the `s3://<bucket>/<key>`, and the exact remediation (`pass --allow-s3-fetch or set AUTOC_ALLOW_S3_FETCH=1`). Multi-gen readers (e.g. `dmp-dump --run-summary`) rethrow `DmpCacheMissError` immediately instead of skipping generations.
  - **Explicit S3 fetch override**: pass `--allow-s3-fetch` (supported by `dmp-dump`, `nnextractor`, `renderer`, `source_dmp_inspect`, `tracker_dmp_inspect`, `autoc`, and `scripts/generate_pngs.sh`) or set env `AUTOC_ALLOW_S3_FETCH=1` (also accepts `true`/`yes`/`on`, case-insensitive). Programmatic `setDmpCacheAllowS3Fetch(bool)` overrides the env var.
  - **Never silent**: every allowed S3 GET logs a visible notice on `stderr` before calling AWS:
    - Cache enabled miss: `[dmp-cache] MISS -> S3 GET s3://<bucket>/<key> (caching to <local_path>)` (then validates/inflates before filling cache via tmp + rename).
    - Cache disabled: `[dmp-cache] DISABLED -> S3 GET s3://<bucket>/<key> (not cached)`.
- **No invalidation**: keys are unique per run-id + gen and never rewritten.
- **Eviction**: `scripts/dmp_cache_sweep.sh` (cross-version utility, so it lives in top-level scripts/): drops entries whose S3
  object is tagged `retain=expire` and older than 30 days; never touches `retain=keep`.
- **Out of scope**: LIST calls (`listAll`, renderer) stay direct.
- Tests: default `/tmp/autoc-dmp-cache` creation when unset, explicit path override, explicit disable (`""`/`0`/`off`/`false`/`none`), cache hit with `allowS3Fetch=false` (zero S3 calls), cache miss / disabled-cache fail-fast with `allowS3Fetch=false`, allowed miss logging `[dmp-cache] MISS -> S3 GET ...` + cache fill, allowed disabled logging `[dmp-cache] DISABLED -> S3 GET ...`, `AUTOC_ALLOW_S3_FETCH=1` env & CLI override precedence, tmp-file atomicity, unwritable dir ⇒ throw, corrupt entry ⇒ throw.
