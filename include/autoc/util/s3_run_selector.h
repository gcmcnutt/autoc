#pragma once
// 035 FR-P07 / FR-P07b — one shared S3 run-selector replacing the duplicated,
// autoc--hardcoded logic in tools/nnextractor.cc + tools/renderer.cc.
// See specs/035-energy-lexicase-objective/contracts/s3-selector.md.
//
// Bucket-relative + uniform-prefix ("autoc-"): the *bucket* is the mode
// discriminator (M1/M2/eval each own bucket), so the same code finds runs in
// any bucket. The `tracker-` run-id prefix (T033) is retired.

#include <functional>
#include <iosfwd>
#include <stdexcept>
#include <string>
#include <vector>

// Forward-declare so this header pulls NO AWS includes — pure-logic consumers
// (the unit tests) compile without the AWS SDK on their include path.
namespace Aws { namespace S3 { class S3Client; } }

namespace autoc {

// Parse the actual generation number out of a dmp key, inverting the 10000-N
// reverse-sort encoding. Accepts "<run-id>/gen<N>.dmp" and ".dmp.zst".
// Returns actualGen = 10000 - N, or -1 if the key doesn't match.
// (Fixes the renderer bug where it returned raw N; nnextractor was correct.)
int extractGenNumber(const std::string& key);

// --- pure pickers (exposed for testing over synthetic lists) ----------------

// Latest run prefix among S3 common-prefixes: the lexicographically-SMALLEST
// "autoc-"-prefixed run-id (reverse-time encoding INT64_MAX-ms ⇒ newer run has a
// smaller id ⇒ smallest string = newest). Non-"autoc-" entries (legacy
// "tracker-", etc.) are ignored. "" if none.
std::string pickLatestRunPrefix(const std::vector<std::string>& commonPrefixes);

// Key of the highest actualGen among dmp keys under a run. "" if none match.
std::string pickLatestGenKey(const std::vector<std::string>& keys);

// --- AWS wrappers (defined in the .cc, which includes the SDK) --------------

// List runs under `bucket`; return the latest run-id prefix (trailing '/').
// Throws std::runtime_error on S3 error or empty bucket (fail-loud, FR-P07).
std::string findLatestRun(const Aws::S3::S3Client& s3, const std::string& bucket);

// Within `runPrefix`, return the key of the latest-gen dmp.
// Throws std::runtime_error on S3 error or no dmp under the prefix (fail-loud).
std::string findLatestGenKey(const Aws::S3::S3Client& s3, const std::string& bucket,
                             const std::string& runPrefix);

// All gen-dmp keys under `runPrefix`, sorted ASCENDING by actualGen (gen 1,2,…).
// For per-gen run-summary analytics straight off the dmps. Empty if none.
std::vector<std::string> listRunGenKeys(const Aws::S3::S3Client& s3, const std::string& bucket,
                                        const std::string& runPrefix);

// --- compressed dmp I/O (FR-P09/P10) — ONE shared path for every tool --------
// Compress/inflate + tag live here so autoc.cc, source_dmp_loader, nnextractor,
// and renderer all leverage the same code (no per-site zstd/get/put boilerplate).

// --- 045 F1: local dmp cache (specs/045-m2-tracking/contracts/dmp-cache.md) --
// A read-through cache in front of the archive, so reports on the training box
// stop re-downloading dmps (S3 egress). S3 stays the record. An entry holds the
// bytes exactly as stored in S3 (compressed for ".zst" keys) at
// <dir>/<bucket>/<key>. When AUTOC_DMP_CACHE is unset, defaults to a created
// /tmp subdir (kDefaultDmpCacheDir, matching /tmp/crrcsim so it cleans on
// reboot). Set AUTOC_DMP_CACHE=<dir> for a custom/persistent path, or set it
// to "", "0", "off", "false", or "none" (case-insensitive) to explicitly
// disable caching. A cache that cannot be created/written, or an entry that
// fails to inflate, throws naming the path; there is no silent fall-back to S3
// (Constitution VII). Keys are unique per run + gen and never rewritten, so
// there is no invalidation.
inline constexpr const char* kDefaultDmpCacheDir = "/tmp/autoc-dmp-cache";

// Thrown by dmpFetchBlobCached() / s3GetDmpBlob() when an object is not in the
// local cache (or caching is disabled) and AWS S3 fetch is not explicitly
// allowed (--allow-s3-fetch or AUTOC_ALLOW_S3_FETCH=1). Subclasses
// std::runtime_error so existing catch sites work unchanged while loop-skipping
// callers (e.g. dmp-dump --run-summary) can rethrow to fail fast.
class DmpCacheMissError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct DmpCacheConfig {
    std::string dir;            // empty ⇒ disabled ({} is the "off" value)
    bool allowS3Fetch = false;  // false ⇒ fail-fast on miss (never silently hit AWS S3)
    bool enabled() const { return !dir.empty(); }
};

// Parse the value of AUTOC_ALLOW_S3_FETCH:
//   - "1", "true", "yes", "on" (case-insensitive) ⇒ true
//   - nullptr, "", "0", "false", "no", "off", or anything else ⇒ false (fail-fast default)
bool dmpCacheAllowS3FetchFromEnvValue(const char* value);

// Process-wide S3 fetch gate for dmp reads (CLI --allow-s3-fetch sets true).
// When no programmatic override is set, falls back to AUTOC_ALLOW_S3_FETCH env
// (default false = fail-fast on cache miss).
void setDmpCacheAllowS3Fetch(bool allow);
void resetDmpCacheAllowS3FetchOverride();
bool dmpCacheAllowS3Fetch();

// Parse the value of AUTOC_DMP_CACHE:
//   - nullptr (unset)                        ⇒ enabled at kDefaultDmpCacheDir
//   - "", "0", "off", "false", "none" (ci)   ⇒ disabled (dir empty)
//   - any other path                         ⇒ enabled at that path
DmpCacheConfig dmpCacheConfigFromEnvValue(const char* value);

// Resolve AUTOC_DMP_CACHE from `value`, ensure the directory exists when
// enabled (creating it via create_directories, throwing naming the path on
// error), and log the resolved state once to `log`.
DmpCacheConfig dmpCacheInitFromEnvValue(const char* value, std::ostream& log);

// The process-wide config: reads AUTOC_DMP_CACHE once via
// dmpCacheInitFromEnvValue() and logs it once to stderr ("dmp cache: <dir>",
// "dmp cache: /tmp/autoc-dmp-cache (default)", or "dmp cache: disabled (...)").
// stderr, because the reports parse the tools' stdout. An uncreatable dir throws.
const DmpCacheConfig& dmpCacheConfigFromEnv();

// <dir>/<bucket>/<key>. Throws on a key that is absolute or contains "..".
std::string dmpCachePath(const DmpCacheConfig& cfg, const std::string& bucket,
                         const std::string& key);

// Read-through fetch of one dmp, returning the inflated cereal blob.
// Hit (when enabled) ⇒ read the entry (corrupt ⇒ throw naming the path;
// fetchRaw() is not called, succeeds even with allowS3Fetch=false).
// Miss (or cache disabled) ⇒ if !cfg.allowS3Fetch, throw DmpCacheMissError
// without calling fetchRaw(); if cfg.allowS3Fetch, log a visible S3 GET notice
// to `log` (stderr by default), call fetchRaw() once, inflate it (a bad archive
// object throws and is NOT cached), then store it (tmp + rename) when enabled.
// `fetchRaw` returns the object's bytes as stored in S3.
std::string dmpFetchBlobCached(const DmpCacheConfig& cfg, const std::string& bucket,
                               const std::string& key,
                               const std::function<std::string()>& fetchRaw);
std::string dmpFetchBlobCached(const DmpCacheConfig& cfg, const std::string& bucket,
                               const std::string& key,
                               const std::function<std::string()>& fetchRaw,
                               std::ostream& log);

// Write-through: store `raw` (the bytes exactly as just written to S3) as the
// entry for bucket/key, tmp + rename. Disabled ⇒ no-op. Throws naming the path
// if the entry cannot be written.
void dmpCacheStore(const DmpCacheConfig& cfg, const std::string& bucket,
                   const std::string& key, const std::string& raw);

// Download bucket/key and return the raw cereal blob, inflating if key ends
// ".zst" (FR-P09), through the local dmp cache unless explicitly disabled (045 F1).
// Fail-loud: throws std::runtime_error on S3 error (read path) and on cache errors.
std::string s3GetDmpBlob(const Aws::S3::S3Client& s3, const std::string& bucket,
                         const std::string& key);

// zstd-compress `blob` and upload to bucket/key (key should end ".dmp.zst"),
// always tagging the object retain=expire (FR-P10) so the bucket lifecycle can
// reap it. Needs IAM s3:PutObject + s3:PutObjectTagging (the tag rides the same
// PutObject). Fail-loud: throws std::runtime_error on any S3 error — no
// warn-and-continue (Constitution VII). Milestone runs are re-tagged
// retain=keep out-of-band. Unless the local cache is explicitly disabled, the
// same compressed bytes are then written through to the local cache (045 F1); a
// cache-write failure after a successful put also throws, naming the path.
void s3PutDmpBlob(const Aws::S3::S3Client& s3, const std::string& bucket,
                  const std::string& key, const std::string& blob);

}  // namespace autoc
