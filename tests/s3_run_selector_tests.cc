// 035 FR-P07 / FR-P07b — shared S3 run-selector contract tests.
// Pure-logic only (extractGenNumber + the synthetic-list pickers); the AWS
// wrappers (findLatestRun/findLatestGenKey) are integration, not unit-tested here.
#include "autoc/util/s3_run_selector.h"

#include <gtest/gtest.h>

#include <string>
#include <vector>

using autoc::extractGenNumber;
using autoc::pickLatestRunPrefix;
using autoc::pickLatestGenKey;

// --- extractGenNumber: inverts the 10000-N encoding, .zst-aware -------------

TEST(S3Selector, ExtractGenInvertsEncoding) {
    // gen9410.dmp ⇒ actual gen 590 (10000-9410). This is the renderer bug fix:
    // renderer previously returned the raw 9410.
    EXPECT_EQ(extractGenNumber("autoc-123-2026.../gen9410.dmp"), 590);
    EXPECT_EQ(extractGenNumber("autoc-123-2026.../gen9200.dmp"), 800);   // final gen
    EXPECT_EQ(extractGenNumber("autoc-123-2026.../gen9999.dmp"), 1);     // gen 1
    EXPECT_EQ(extractGenNumber("autoc-123-2026.../gen9999.dmp.zst"), 1); // .zst variant
    EXPECT_EQ(extractGenNumber("autoc-123-2026.../gen9410.dmp.zst"), 590);
}

TEST(S3Selector, ExtractGenRejectsMalformed) {
    EXPECT_EQ(extractGenNumber("autoc-123/notagen.dmp"), -1);
    EXPECT_EQ(extractGenNumber("autoc-123/gen9410.txt"), -1);
    EXPECT_EQ(extractGenNumber(""), -1);
    EXPECT_EQ(extractGenNumber("autoc-123/"), -1);
}

// --- pickLatestRunPrefix: greatest autoc- string = newest, tracker- ignored -

TEST(S3Selector, PickLatestRunNewestByReverseTime) {
    // Reverse-time encoding (id number = INT64_MAX - ms): the run created LATER
    // (Jun 4) has the SMALLER number/string, and is the "latest run". So the
    // picker returns the lexicographically-SMALLEST autoc- id.
    std::vector<std::string> prefixes = {
        "autoc-9223370256441628515-2026-06-02T15:12:27Z/",  // Jun 2, larger number (older)
        "autoc-9223370256301596645-2026-06-04T06:06:19Z/",  // Jun 4, smaller number (NEWEST)
    };
    EXPECT_EQ(pickLatestRunPrefix(prefixes),
              "autoc-9223370256301596645-2026-06-04T06:06:19Z/");
}

TEST(S3Selector, PickLatestRunIgnoresNonAutocPrefixes) {
    std::vector<std::string> prefixes = {
        "tracker-9223370256301596645-2026-06-04T06:06:19Z/",  // legacy, retired — ignored
        "autoc-9223370256441628515-2026-06-02T15:12:27Z/",    // only autoc- candidate
        "misc-folder/",
    };
    EXPECT_EQ(pickLatestRunPrefix(prefixes),
              "autoc-9223370256441628515-2026-06-02T15:12:27Z/");
}

TEST(S3Selector, PickLatestRunEmptyWhenNoAutoc) {
    std::vector<std::string> prefixes = {"tracker-abc/", "other/"};
    EXPECT_EQ(pickLatestRunPrefix(prefixes), "");
}

// --- pickLatestGenKey: max actualGen --------------------------------------

TEST(S3Selector, PickLatestGenHighestActualGen) {
    std::vector<std::string> keys = {
        "autoc-123/gen9999.dmp",      // gen 1
        "autoc-123/gen9410.dmp.zst",  // gen 590  ← latest
        "autoc-123/gen9800.dmp",      // gen 200
    };
    EXPECT_EQ(pickLatestGenKey(keys), "autoc-123/gen9410.dmp.zst");
}

TEST(S3Selector, PickLatestGenEmptyWhenNoDmp) {
    std::vector<std::string> keys = {"autoc-123/", "autoc-123/notes.txt"};
    EXPECT_EQ(pickLatestGenKey(keys), "");
}

// --- 045 F1 / US1 T005 — local dmp cache, read-through (contracts/dmp-cache.md)
// Pure file-system logic with an injected fetch, so no AWS is needed here.
#include "autoc/util/zstd_io.h"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace {
namespace fs = std::filesystem;

std::string slurp(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}
void spit(const fs::path& p, const std::string& bytes) {
    fs::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary);
    out << bytes;
}

class DmpCache : public ::testing::Test {
protected:
    void SetUp() override {
        const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
        root = fs::temp_directory_path() /
               ("autoc_dmp_cache_" + std::to_string(::getpid()) + "_" + info->name());
        fs::remove_all(root);
        fs::create_directories(root);
        cfg.dir = (root / "cache").string();
        cfg.allowS3Fetch = false;  // fail-fast default
        raw = autoc::zstdCompress(blob);
    }
    void TearDown() override { fs::remove_all(root); }

    autoc::DmpCacheConfig cfgAllowingS3() const {
        autoc::DmpCacheConfig c = cfg;
        c.allowS3Fetch = true;
        return c;
    }

    std::string fetchCounting() { ++calls; return raw; }
    std::function<std::string()> fetcher() { return [this] { return fetchCounting(); }; }

    fs::path root;
    autoc::DmpCacheConfig cfg;
    const std::string bucket = "autoc-m1";
    const std::string key = "autoc-9223370244339188361-2026-10-20T16:59:47.446Z/gen9200.dmp.zst";
    const std::string blob = std::string("cereal-blob-bytes\0with-a-nul", 28);
    std::string raw;
    int calls = 0;
};
}  // namespace

TEST(DmpCacheConfig, UnsetDefaultsToTmpSubdir) {
    const auto c = autoc::dmpCacheConfigFromEnvValue(nullptr);
    EXPECT_TRUE(c.enabled());
    EXPECT_FALSE(c.allowS3Fetch);
    EXPECT_EQ(c.dir, autoc::kDefaultDmpCacheDir);
    EXPECT_EQ(c.dir.rfind("/tmp/", 0), 0u) << "default cache must live under /tmp/: " << c.dir;
}

TEST(DmpCacheConfig, ExplicitDisableValuesDisableCache) {
    for (const char* v : {"", "0", "off", "OFF", "Off", "false", "FALSE", "none", "NONE"}) {
        const auto c = autoc::dmpCacheConfigFromEnvValue(v);
        EXPECT_FALSE(c.enabled()) << "expected disabled for AUTOC_DMP_CACHE='" << v << "'";
        EXPECT_FALSE(c.allowS3Fetch);
        EXPECT_TRUE(c.dir.empty());
    }
}

TEST(DmpCacheConfig, ExplicitPathOverridesDefault) {
    const auto c = autoc::dmpCacheConfigFromEnvValue("/data/dmp-cache");
    EXPECT_TRUE(c.enabled());
    EXPECT_FALSE(c.allowS3Fetch);
    EXPECT_EQ(c.dir, "/data/dmp-cache");
}

TEST(DmpCacheConfig, AllowS3FetchEnvValueParsing) {
    EXPECT_FALSE(autoc::dmpCacheAllowS3FetchFromEnvValue(nullptr));
    for (const char* v : {"", "0", "false", "FALSE", "no", "NO", "off", "OFF", "maybe"}) {
        EXPECT_FALSE(autoc::dmpCacheAllowS3FetchFromEnvValue(v))
            << "expected false for AUTOC_ALLOW_S3_FETCH='" << v << "'";
    }
    for (const char* v : {"1", "true", "TRUE", "True", "yes", "YES", "on", "ON"}) {
        EXPECT_TRUE(autoc::dmpCacheAllowS3FetchFromEnvValue(v))
            << "expected true for AUTOC_ALLOW_S3_FETCH='" << v << "'";
    }
}

TEST(DmpCacheConfig, AllowS3FetchProcessEnvAndCliOverride) {
    struct EnvGuard {
        bool hadPrev = false;
        std::string prev;
        EnvGuard() {
            if (const char* v = std::getenv("AUTOC_ALLOW_S3_FETCH")) {
                hadPrev = true;
                prev = v;
            }
            autoc::resetDmpCacheAllowS3FetchOverride();
        }
        ~EnvGuard() {
            autoc::resetDmpCacheAllowS3FetchOverride();
            if (hadPrev) {
                ::setenv("AUTOC_ALLOW_S3_FETCH", prev.c_str(), 1);
            } else {
                ::unsetenv("AUTOC_ALLOW_S3_FETCH");
            }
        }
    } guard;

    ::unsetenv("AUTOC_ALLOW_S3_FETCH");
    EXPECT_FALSE(autoc::dmpCacheAllowS3Fetch());

    ::setenv("AUTOC_ALLOW_S3_FETCH", "1", 1);
    EXPECT_TRUE(autoc::dmpCacheAllowS3Fetch());

    ::setenv("AUTOC_ALLOW_S3_FETCH", "0", 1);
    EXPECT_FALSE(autoc::dmpCacheAllowS3Fetch());

    autoc::setDmpCacheAllowS3Fetch(true);
    EXPECT_TRUE(autoc::dmpCacheAllowS3Fetch());

    ::setenv("AUTOC_ALLOW_S3_FETCH", "1", 1);
    autoc::setDmpCacheAllowS3Fetch(false);
    EXPECT_FALSE(autoc::dmpCacheAllowS3Fetch());

    autoc::resetDmpCacheAllowS3FetchOverride();
    EXPECT_TRUE(autoc::dmpCacheAllowS3Fetch());
}

TEST_F(DmpCache, InitUnsetCreatesDefaultTmpSubdir) {
    std::ostringstream log;
    const auto c = autoc::dmpCacheInitFromEnvValue(nullptr, log);
    EXPECT_TRUE(c.enabled());
    EXPECT_EQ(c.dir, autoc::kDefaultDmpCacheDir);
    EXPECT_TRUE(fs::is_directory(c.dir));
    EXPECT_NE(log.str().find(autoc::kDefaultDmpCacheDir), std::string::npos) << log.str();
    EXPECT_NE(log.str().find("(default)"), std::string::npos) << log.str();
}

TEST_F(DmpCache, InitExplicitOverrideCreatesCustomDir) {
    const fs::path customDir = root / "custom-override" / "nested";
    ASSERT_FALSE(fs::exists(customDir));
    std::ostringstream log;
    const auto c = autoc::dmpCacheInitFromEnvValue(customDir.c_str(), log);
    EXPECT_TRUE(c.enabled());
    EXPECT_EQ(c.dir, customDir.string());
    EXPECT_TRUE(fs::is_directory(customDir));
    EXPECT_NE(log.str().find(customDir.string()), std::string::npos) << log.str();
    EXPECT_EQ(log.str().find("(default)"), std::string::npos) << log.str();
}

TEST_F(DmpCache, InitExplicitDisableCreatesNothing) {
    for (const char* v : {"", "0", "off"}) {
        std::ostringstream log;
        const auto c = autoc::dmpCacheInitFromEnvValue(v, log);
        EXPECT_FALSE(c.enabled());
        EXPECT_NE(log.str().find("disabled"), std::string::npos) << log.str();
    }
    EXPECT_FALSE(fs::exists(cfg.dir));
}

TEST_F(DmpCache, InitUncreatableDirThrowsNamingPath) {
    const fs::path regularFile = root / "a-regular-file";
    spit(regularFile, "x");
    const fs::path underFile = regularFile / "cache";

    for (const fs::path& bad : {underFile, regularFile}) {
        std::ostringstream log;
        try {
            autoc::dmpCacheInitFromEnvValue(bad.c_str(), log);
            FAIL() << "expected throw for uncreatable dir: " << bad;
        } catch (const std::runtime_error& e) {
            EXPECT_NE(std::string(e.what()).find(bad.string()), std::string::npos) << e.what();
        }
    }
}

TEST_F(DmpCache, PathIsDirBucketKey) {
    EXPECT_EQ(autoc::dmpCachePath(cfg, bucket, key), cfg.dir + "/" + bucket + "/" + key);
}

TEST_F(DmpCache, CacheHitSucceedsWhenS3FetchDisallowed) {
    autoc::dmpCacheStore(cfg, bucket, key, raw);
    std::ostringstream log;
    ASSERT_FALSE(cfg.allowS3Fetch);
    EXPECT_EQ(autoc::dmpFetchBlobCached(cfg, bucket, key, fetcher(), log), blob);
    EXPECT_EQ(calls, 0);
    EXPECT_TRUE(log.str().empty()) << "cache hit should not log S3 GET: " << log.str();
}

TEST_F(DmpCache, CacheMissFailsFastWhenS3FetchDisallowed) {
    const fs::path expectedPath = autoc::dmpCachePath(cfg, bucket, key);
    std::ostringstream log;
    ASSERT_FALSE(cfg.allowS3Fetch);
    try {
        autoc::dmpFetchBlobCached(cfg, bucket, key, fetcher(), log);
        FAIL() << "expected DmpCacheMissError on cache miss with allowS3Fetch=false";
    } catch (const autoc::DmpCacheMissError& e) {
        const std::string msg(e.what());
        EXPECT_NE(msg.find(expectedPath.string()), std::string::npos) << msg;
        EXPECT_NE(msg.find("s3://" + bucket + "/" + key), std::string::npos) << msg;
        EXPECT_NE(msg.find("--allow-s3-fetch"), std::string::npos) << msg;
        EXPECT_NE(msg.find("AUTOC_ALLOW_S3_FETCH=1"), std::string::npos) << msg;
    }
    EXPECT_EQ(calls, 0);
    EXPECT_FALSE(fs::exists(expectedPath));
    EXPECT_TRUE(log.str().empty()) << log.str();
}

TEST_F(DmpCache, MissAllowedLogsToStderrAndPopulatesCacheThenHits) {
    std::ostringstream log;
    const auto allowCfg = cfgAllowingS3();
    EXPECT_EQ(autoc::dmpFetchBlobCached(allowCfg, bucket, key, fetcher(), log), blob);
    EXPECT_EQ(calls, 1);
    const fs::path p = autoc::dmpCachePath(cfg, bucket, key);
    ASSERT_TRUE(fs::exists(p));
    EXPECT_EQ(slurp(p), raw);  // the cache holds the COMPRESSED bytes, exactly as in S3
    EXPECT_NE(log.str().find("[dmp-cache] MISS -> S3 GET s3://" + bucket + "/" + key),
              std::string::npos) << log.str();
    EXPECT_NE(log.str().find(p.string()), std::string::npos) << log.str();

    // Subsequent read succeeds even with allowS3Fetch=false and logs nothing.
    std::ostringstream hitLog;
    EXPECT_EQ(autoc::dmpFetchBlobCached(cfg, bucket, key, fetcher(), hitLog), blob);
    EXPECT_EQ(calls, 1);  // second read is local
    EXPECT_TRUE(hitLog.str().empty()) << hitLog.str();
}

TEST_F(DmpCache, NoTmpFileLeftAfterFill) {
    std::ostringstream log;
    autoc::dmpFetchBlobCached(cfgAllowingS3(), bucket, key, fetcher(), log);
    const fs::path dir = fs::path(autoc::dmpCachePath(cfg, bucket, key)).parent_path();
    int entries = 0;
    for (const auto& e : fs::directory_iterator(dir)) {
        ++entries;
        EXPECT_EQ(e.path().filename().string().find(".tmp."), std::string::npos) << e.path();
    }
    EXPECT_EQ(entries, 1);
}

TEST_F(DmpCache, StrayPartialTmpIsNeverRead) {
    const fs::path p = autoc::dmpCachePath(cfg, bucket, key);
    spit(p.string() + ".tmp.999", "partial-garbage");
    std::ostringstream log;
    EXPECT_EQ(autoc::dmpFetchBlobCached(cfgAllowingS3(), bucket, key, fetcher(), log), blob);
    EXPECT_EQ(calls, 1);  // a miss: the tmp file is not the entry
}

TEST_F(DmpCache, CorruptEntryThrowsNamingPathWithoutRefetch) {
    const fs::path p = autoc::dmpCachePath(cfg, bucket, key);
    spit(p, "not-a-zstd-frame");
    std::ostringstream log;
    try {
        autoc::dmpFetchBlobCached(cfgAllowingS3(), bucket, key, fetcher(), log);
        FAIL() << "expected a throw on a corrupt cache entry";
    } catch (const std::runtime_error& e) {
        EXPECT_NE(std::string(e.what()).find(p.string()), std::string::npos) << e.what();
    }
    EXPECT_EQ(calls, 0);  // no silent fall-back to S3 (Constitution VII)
}

TEST_F(DmpCache, UnwritableCacheThrowsNamingPath) {
    spit(root / "a-regular-file", "x");
    cfg.dir = (root / "a-regular-file" / "cache").string();  // a dir under a file: cannot be created
    std::ostringstream log;
    try {
        autoc::dmpFetchBlobCached(cfgAllowingS3(), bucket, key, fetcher(), log);
        FAIL() << "expected a throw when the cache cannot be written";
    } catch (const std::runtime_error& e) {
        EXPECT_NE(std::string(e.what()).find(cfg.dir), std::string::npos) << e.what();
    }
}

TEST_F(DmpCache, DisabledFailsFastWhenS3FetchDisallowed) {
    const autoc::DmpCacheConfig off{};
    std::ostringstream log;
    try {
        autoc::dmpFetchBlobCached(off, bucket, key, fetcher(), log);
        FAIL() << "expected DmpCacheMissError when cache disabled and allowS3Fetch=false";
    } catch (const autoc::DmpCacheMissError& e) {
        const std::string msg(e.what());
        EXPECT_NE(msg.find("s3://" + bucket + "/" + key), std::string::npos) << msg;
        EXPECT_NE(msg.find("--allow-s3-fetch"), std::string::npos) << msg;
        EXPECT_NE(msg.find("AUTOC_ALLOW_S3_FETCH=1"), std::string::npos) << msg;
    }
    EXPECT_EQ(calls, 0);
}

TEST_F(DmpCache, DisabledAlwaysFetchesLogsAndWritesNothingWhenAllowed) {
    autoc::DmpCacheConfig off{};
    off.allowS3Fetch = true;
    std::ostringstream log;
    EXPECT_EQ(autoc::dmpFetchBlobCached(off, bucket, key, fetcher(), log), blob);
    EXPECT_EQ(autoc::dmpFetchBlobCached(off, bucket, key, fetcher(), log), blob);
    EXPECT_EQ(calls, 2);
    EXPECT_FALSE(fs::exists(cfg.dir));
    EXPECT_NE(log.str().find("[dmp-cache] DISABLED -> S3 GET s3://" + bucket + "/" + key),
              std::string::npos) << log.str();
}

TEST_F(DmpCache, LegacyUncompressedKeyIsStoredAsIs) {
    const std::string legacyKey = "autoc-1/gen9990.dmp";
    raw = blob;  // a legacy .dmp is stored and served uncompressed
    std::ostringstream log;
    EXPECT_EQ(autoc::dmpFetchBlobCached(cfgAllowingS3(), bucket, legacyKey, fetcher(), log), blob);
    EXPECT_EQ(autoc::dmpFetchBlobCached(cfg, bucket, legacyKey, fetcher(), log), blob);
    EXPECT_EQ(calls, 1);
}

TEST_F(DmpCache, CorruptS3ObjectIsNotCached) {
    raw = "not-a-zstd-frame";  // a bad object in the archive must not poison the cache
    std::ostringstream log;
    EXPECT_THROW(autoc::dmpFetchBlobCached(cfgAllowingS3(), bucket, key, fetcher(), log),
                 std::runtime_error);
    EXPECT_FALSE(fs::exists(autoc::dmpCachePath(cfg, bucket, key)));
}

// --- 045 F1 / US1 T010 — write-through (dmpCacheStore, used by s3PutDmpBlob) --

TEST_F(DmpCache, StoreWritesEntryAndFetchThenHits) {
    autoc::dmpCacheStore(cfg, bucket, key, raw);
    const fs::path p = autoc::dmpCachePath(cfg, bucket, key);
    ASSERT_TRUE(fs::exists(p));
    EXPECT_EQ(slurp(p), raw);
    std::ostringstream log;
    EXPECT_EQ(autoc::dmpFetchBlobCached(cfg, bucket, key, fetcher(), log), blob);
    EXPECT_EQ(calls, 0);  // a run's own dmps never leave the archive again
    int entries = 0;
    for (const auto& e : fs::directory_iterator(p.parent_path())) { ++entries; (void)e; }
    EXPECT_EQ(entries, 1);  // tmp + rename: no tmp file left behind
}

TEST_F(DmpCache, StoreUnwritableThrowsNamingPath) {
    spit(root / "a-regular-file", "x");
    cfg.dir = (root / "a-regular-file" / "cache").string();
    try {
        autoc::dmpCacheStore(cfg, bucket, key, raw);
        FAIL() << "expected a throw when the cache cannot be written";
    } catch (const std::runtime_error& e) {
        EXPECT_NE(std::string(e.what()).find(cfg.dir), std::string::npos) << e.what();
    }
}

TEST_F(DmpCache, StoreDisabledWritesNothing) {
    autoc::dmpCacheStore(autoc::DmpCacheConfig{}, bucket, key, raw);
    EXPECT_FALSE(fs::exists(cfg.dir));
}
