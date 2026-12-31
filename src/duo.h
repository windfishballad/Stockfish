// Two engines which search the same position at the same time, and read each other's tables. This file is the same in
// both. It has no dependency on either of them.
//
//  - The hash table of Stockfish stays in its own memory, with its large pages. A small shared file says where it is, and
//    lc0 reads it from there. So both must run on the same Linux system, as the same user.
//  - lc0 writes a table with what Stockfish needs, in a shared file: value, visits and most visited moves.
//
// Nobody waits for the other. Reads can be racy, the entries are checked with their key.
//
// Positions have the key of Stockfish in both tables, and moves its 16 bits.

#ifndef DUO_H_INCLUDED
#define DUO_H_INCLUDED

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/uio.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

namespace duo {

constexpr std::uint64_t kMagic = 0x34306f7564636c73ULL;  // Changes with the format.

inline std::uint64_t MulHi(std::uint64_t a, std::uint64_t b) {
  __extension__ using uint128 = unsigned __int128;
  return static_cast<std::uint64_t>((uint128(a) * uint128(b)) >> 64);
}

// The random numbers of the keys, as in zobrist.h of Stockfish. Pieces are P N B R Q K = 1 to 6, plus 8 for Black.
struct Zobrist {
  std::uint64_t psq[16][64] = {};
  std::uint64_t en_passant[8] = {};
  std::uint64_t castling[16] = {};

  Zobrist() {
    std::uint64_t s = 1070372;
    auto next = [&s] {
      s ^= s >> 12;
      s ^= s << 25;
      s ^= s >> 27;
      return (s * 2685821657736338717ULL) << 1;
    };
    for (int color = 0; color < 16; color += 8) {
      for (int type = 1; type <= 6; ++type) {
        for (int square = 0; square < 64; ++square) psq[color + type][square] = next();
      }
    }
    for (int file = 0; file < 8; ++file) psq[1][56 + file] = psq[9][file] = 0;
    for (auto& x : en_passant) x = next();
    for (auto& x : castling) x = next();
  }

  // The key as the hash table uses it.
  static std::uint64_t WithRule50(std::uint64_t key, int rule50) {
    return rule50 < 14 ? key : key ^ MakeKey((rule50 - 14) / 8);
  }
  // make_key() of Stockfish, always even.
  static std::uint64_t MakeKey(std::uint64_t seed) {
    return (seed * 6364136223846793005ULL + 1442695040888963407ULL) << 1;
  }
};

// Tells whether both have the same numbers.
template <typename Psq, typename EnPassant, typename Castling>
std::uint64_t ZobristCheck(const Psq& psq, const EnPassant& en_passant, const Castling& castling) {
  std::uint64_t h = 0;
  auto add = [&h](std::uint64_t x) { h = (h ^ x) * 0x9e3779b97f4a7c15ULL + (h >> 29); };
  for (int color = 0; color < 16; color += 8) {
    for (int type = 1; type <= 6; ++type) {
      for (int square = 0; square < 64; ++square) add(psq[color + type][square]);
    }
  }
  for (int i = 0; i < 8; ++i) add(en_passant[i]);
  for (int i = 0; i < 16; ++i) add(castling[i]);
  return h;
}

inline std::string FileName(const std::string& name, const char* engine) {
  return "/dev/shm/duo-" + name + "." + engine;
}

// A shared file in memory.
class SharedFile {
 public:
  SharedFile() = default;
  SharedFile(const SharedFile&) = delete;
  SharedFile& operator=(const SharedFile&) = delete;
  ~SharedFile() { Close(); }

  // Replaces an existing file, so the ones who have the old one keep it.
  bool Create(const std::string& path, std::size_t size) {
    Close();
    ::unlink(path.c_str());
    const int fd = ::open(path.c_str(), O_CREAT | O_EXCL | O_RDWR | O_CLOEXEC, 0600);
    if (fd < 0) return false;
    if (size >= kLargePage) size = (size + kLargePage - 1) / kLargePage * kLargePage;
    // Writing to a full /dev/shm would stop the program.
    struct statvfs space;
    const bool ok = ::fstatvfs(fd, &space) == 0 && space.f_bavail * space.f_bsize > size + (std::size_t(64) << 20) &&
                    ::ftruncate(fd, static_cast<off_t>(size)) == 0 && Map(fd, size, PROT_READ | PROT_WRITE);
    // Now and not during the search. Only the first write can get large pages, posix_fallocate doesn't.
    if (ok) std::memset(data_, 0, size);
    ::close(fd);
    created_ = path;
    if (!ok) Close();
    return ok;
  }

  // Opens the file, or does nothing if it is the one which is open already. Returns whether a file is open.
  bool Open(const std::string& path) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
      Close();
      return false;
    }
    struct stat s;
    const bool ok = ::fstat(fd, &s) == 0 && s.st_size > 0;
    if (ok && !(data_ && inode_ == s.st_ino)) {
      Close();
      Map(fd, static_cast<std::size_t>(s.st_size), PROT_READ);
      inode_ = s.st_ino;
    }
    ::close(fd);
    if (!ok) Close();
    return data_;
  }

  void Close() {
    if (data_) ::munmap(data_, size_);
    if (!created_.empty()) ::unlink(created_.c_str());
    data_ = nullptr;
    size_ = 0;
    created_.clear();
  }

  char* data() const { return data_; }
  std::size_t size() const { return size_; }

 private:
  bool Map(int fd, std::size_t size, int protection) {
    void* p = ::mmap(nullptr, size, protection, MAP_SHARED, fd, 0);
    if (p == MAP_FAILED) return false;
    // Only if the system allows it for shared memory.
    if (size >= kLargePage) ::madvise(p, size, MADV_HUGEPAGE);
    data_ = static_cast<char*>(p);
    size_ = size;
    return true;
  }

  static constexpr std::size_t kLargePage = std::size_t(2) << 20;

  char* data_ = nullptr;
  std::size_t size_ = 0;
  ino_t inode_ = 0;
  std::string created_;
};

// ---------------------------------------------------------------------------------------------------------------------
// The table of Stockfish

constexpr std::size_t kClusterBytes = 32;
constexpr int kDepthOffset = -3;  // DEPTH_NONE

enum Bound { kNoBound, kUpper, kLower, kExact };

struct SfEntry {
  std::uint16_t move;  // 0 if there is none.
  std::int16_t value;  // For the side to move, 32002 if there is none. Mates are counted from the position.
  std::int16_t eval;
  int depth;
  Bound bound;
};

struct SfHeader {
  std::atomic<std::uint64_t> magic;
  std::int64_t pid;
  std::uint64_t zobrist_check;
  std::atomic<std::uint64_t> table;
  std::atomic<std::uint64_t> cluster_count;
};

// Used by Stockfish to say where its table is.
class SfAnnouncer {
 public:
  bool Start(const std::string& name, std::uint64_t zobrist_check) {
    if (!file_.Create(FileName(name, "sf"), sizeof(SfHeader))) return false;
    // Some systems only let a process read the memory of the ones it started.
    ::prctl(PR_SET_PTRACER, PR_SET_PTRACER_ANY, 0, 0, 0);
    auto* h = header();
    h->pid = ::getpid();
    h->zobrist_check = zobrist_check;
    h->magic.store(kMagic, std::memory_order_release);
    return true;
  }
  void Stop() { file_.Close(); }
  void SetTable(const void* table, std::uint64_t cluster_count) {
    if (!header()) return;
    header()->cluster_count = 0;
    header()->table = reinterpret_cast<std::uintptr_t>(table);
    header()->cluster_count = cluster_count;
  }

 private:
  SfHeader* header() const { return reinterpret_cast<SfHeader*>(file_.data()); }
  SharedFile file_;
};

// Used by lc0 to read it.
class SfTable {
 public:
  // To call before each search, and not during one. Returns whether the table can be read. If not, @error says why.
  bool Open(const std::string& name, std::string* error) {
    ok_ = false;
    if (!file_.Open(FileName(name, "sf")) || header()->magic.load(std::memory_order_acquire) != kMagic) {
      *error = "no table of Stockfish";
    } else if (const Zobrist z; ZobristCheck(z.psq, z.en_passant, z.castling) != header()->zobrist_check) {
      *error = "this Stockfish has other keys";
    } else {
      char cluster[kClusterBytes];
      ok_ = Read(0, cluster);
      if (!ok_) *error = "can't read the memory of Stockfish";
    }
    return ok_;
  }
  bool ok() const { return ok_; }

  bool Probe(std::uint64_t key, SfEntry* entry) const {
    alignas(8) char cluster[kClusterBytes];
    return ok_ && Read(key, cluster) && Find(key, cluster, entry);
  }

  // The same for many, which is much faster. Entries which are not found get no move and no bound.
  void ProbeMany(const std::uint64_t* keys, SfEntry* entries, std::size_t count) const {
    constexpr std::size_t kMany = 256;
    alignas(64) char clusters[kMany * kClusterBytes];
    iovec remote[kMany];
    const std::uint64_t cluster_count = ok_ ? header()->cluster_count.load() : 0;
    for (std::size_t start = 0; start < count; start += kMany) {
      const std::size_t n = count - start < kMany ? count - start : kMany;
      ::ssize_t got = 0;
      if (cluster_count) {
        const std::uint64_t table = header()->table;
        for (std::size_t i = 0; i < n; ++i) {
          remote[i] = {reinterpret_cast<void*>(table + MulHi(keys[start + i], cluster_count) * kClusterBytes),
                       kClusterBytes};
        }
        iovec local{clusters, n * kClusterBytes};
        got = ::process_vm_readv(static_cast<pid_t>(header()->pid), &local, 1, remote, n, 0);
      }
      for (std::size_t i = 0; i < n; ++i) {
        SfEntry& entry = entries[start + i];
        if (static_cast<::ssize_t>((i + 1) * kClusterBytes) > got ||
            !Find(keys[start + i], clusters + i * kClusterBytes, &entry)) {
          entry = {0, 0, 0, 0, kNoBound};
        }
      }
    }
  }

 private:
  static bool Find(std::uint64_t key, const char* cluster, SfEntry* entry) {
    std::uint64_t keys;
    std::memcpy(&keys, cluster, 8);
    for (int i = 0; i < 3; ++i) {
      constexpr std::uint64_t kMask = (1 << 21) - 1;
      if (((keys >> (21 * i)) ^ key) & kMask) continue;
      const char* e = cluster + 8 + 8 * i;
      const auto depth = static_cast<std::uint8_t>(e[0]);
      if (!depth) return false;
      entry->depth = depth + kDepthOffset;
      entry->bound = static_cast<Bound>((static_cast<std::uint8_t>(e[1]) >> 5) & 3);
      std::memcpy(&entry->move, e + 2, 2);
      std::memcpy(&entry->value, e + 4, 2);
      std::memcpy(&entry->eval, e + 6, 2);
      return true;
    }
    return false;
  }

  const SfHeader* header() const { return reinterpret_cast<const SfHeader*>(file_.data()); }
  bool Read(std::uint64_t key, char* cluster) const {
    const std::uint64_t count = header()->cluster_count;
    if (!count) return false;
    iovec local{cluster, kClusterBytes};
    iovec remote{reinterpret_cast<void*>(header()->table + MulHi(key, count) * kClusterBytes), kClusterBytes};
    return ::process_vm_readv(static_cast<pid_t>(header()->pid), &local, 1, &remote, 1, 0) ==
           static_cast<ssize_t>(kClusterBytes);
  }

  SharedFile file_;
  bool ok_ = false;
};

// ---------------------------------------------------------------------------------------------------------------------
// The table of lc0

constexpr int kMoves = 4;

struct Lc0Data {
  float visits = 0;
  float q = 0;                         // W - L for the side to move, only from the own values of lc0.
  std::uint16_t moves[kMoves] = {};    // The most visited first, 0 if there are no more.
  std::uint16_t shares[kMoves] = {};   // Their parts of the visits of all the moves, 65535 is all of them.
};

struct Lc0Entry {
  std::atomic<std::uint64_t> check, value, moves, shares;
};
static_assert(sizeof(Lc0Entry) == 32);

struct alignas(64) Lc0Header {
  std::atomic<std::uint64_t> magic;
  std::uint64_t bucket_count;
  std::uint64_t filter_mask;  // Bits - 1, a power of two.
};

// In front of the table is a filter with a bit for each position. It is small enough for the caches of the processor, so
// a reader learns there that most of the positions are missing. Without it, each of them would be a read of the memory.
class Lc0Table {
 public:
  bool Create(const std::string& name, std::size_t megabytes) {
    const std::uint64_t buckets = megabytes * 1024 * 1024 / sizeof(Bucket);
    // 8 bits for each entry, up to 8 MB.
    std::uint64_t filter_bits = std::uint64_t(1) << 26;
    while (filter_bits > buckets * 16 && filter_bits > 512) filter_bits /= 2;
    if (!file_.Create(FileName(name, "lc0"), sizeof(Lc0Header) + filter_bits / 8 + buckets * sizeof(Bucket))) {
      return false;
    }
    header()->bucket_count = buckets;
    header()->filter_mask = filter_bits - 1;
    filter_used_ = 0;
    header()->magic.store(kMagic, std::memory_order_release);
    Setup();
    return true;
  }
  bool Open(const std::string& name) {
    buckets_ = nullptr;
    if (file_.Open(FileName(name, "lc0")) && header()->magic.load(std::memory_order_acquire) == kMagic) Setup();
    return ok();
  }
  void Close() {
    buckets_ = nullptr;
    file_.Close();
  }
  void Clear() {
    if (ok()) ClearFilter();
    for (std::uint64_t i = 0; ok() && i < count_; ++i) {
      for (auto& e : buckets_[i].entries) {
        e.check.store(0, std::memory_order_relaxed);
        e.value.store(0, std::memory_order_relaxed);
      }
    }
  }
  bool ok() const { return buckets_; }

  // For the writer, before a search. A full filter would let everything pass, then it starts again. The positions which
  // are written again are back in it, the others are only found by readers who don't ask it.
  void NewSearch() {
    if (ok() && filter_used_ > filter_mask_ / 4) ClearFilter();
  }

  void Write(std::uint64_t key, const Lc0Data& data, std::uint16_t generation) {
    auto& word = filter_[(key & filter_mask_) / 64];
    const std::uint64_t bit = std::uint64_t(1) << (key % 64);
    // Most are there already, and the readers can keep their copy of the line.
    if (!(word.load(std::memory_order_relaxed) & bit) && !(word.fetch_or(bit, std::memory_order_relaxed) & bit)) {
      filter_used_.fetch_add(1, std::memory_order_relaxed);
    }
    Bucket& bucket = buckets_[MulHi(key, count_)];
    Lc0Entry* target = nullptr;
    float lowest = 0;
    for (auto& e : bucket.entries) {
      const std::uint64_t v = e.value.load(std::memory_order_relaxed);
      if (KeyOf(e) == key) {
        // The same position can have several nodes.
        if (Generation(v) == generation && Visits(v) > data.visits) return;
        target = &e;
        break;
      }
      // An empty place first, then what an earlier search has left, then the least visited.
      const float worth = !v ? -2.0f : Generation(v) == generation ? Visits(v) : -1.0f;
      if (!target || worth < lowest) {
        target = &e;
        lowest = worth;
      }
    }
    std::uint32_t visits;
    std::memcpy(&visits, &data.visits, 4);
    const auto q = static_cast<std::uint16_t>(static_cast<std::int16_t>(std::lround(data.q * 32767.0f)));
    const std::uint64_t value = visits | std::uint64_t(q) << 32 | std::uint64_t(generation) << 48;
    std::uint64_t moves, shares;
    std::memcpy(&moves, data.moves, 8);
    std::memcpy(&shares, data.shares, 8);
    target->check.store(key ^ value ^ moves ^ shares, std::memory_order_relaxed);
    target->value.store(value, std::memory_order_relaxed);
    target->moves.store(moves, std::memory_order_relaxed);
    target->shares.store(shares, std::memory_order_relaxed);
  }

  void PrefetchFilter(std::uint64_t key) const { __builtin_prefetch(&filter_[(key & filter_mask_) / 64]); }
  // Whether the position can be in the table.
  bool MayHave(std::uint64_t key) const {
    return filter_[(key & filter_mask_) / 64].load(std::memory_order_relaxed) >> (key % 64) & 1;
  }

  bool Probe(std::uint64_t key, Lc0Data* data) const {
    for (const auto& e : buckets_[MulHi(key, count_)].entries) {
      const std::uint64_t check = e.check.load(std::memory_order_relaxed);
      const std::uint64_t value = e.value.load(std::memory_order_relaxed);
      const std::uint64_t moves = e.moves.load(std::memory_order_relaxed);
      const std::uint64_t shares = e.shares.load(std::memory_order_relaxed);
      if (!value || (check ^ value ^ moves ^ shares) != key) continue;
      data->visits = Visits(value);
      data->q = static_cast<std::int16_t>(value >> 32) / 32767.0f;
      std::memcpy(data->moves, &moves, 8);
      std::memcpy(data->shares, &shares, 8);
      return true;
    }
    return false;
  }

  void Prefetch(std::uint64_t key) const { __builtin_prefetch(&buckets_[MulHi(key, count_)]); }

 private:
  struct alignas(64) Bucket {
    Lc0Entry entries[2];
  };

  static std::uint64_t KeyOf(const Lc0Entry& e) {
    return e.check.load(std::memory_order_relaxed) ^ e.value.load(std::memory_order_relaxed) ^
           e.moves.load(std::memory_order_relaxed) ^ e.shares.load(std::memory_order_relaxed);
  }
  static float Visits(std::uint64_t value) {
    const auto x = static_cast<std::uint32_t>(value);
    float visits;
    std::memcpy(&visits, &x, 4);
    return visits;
  }
  static std::uint16_t Generation(std::uint64_t value) { return static_cast<std::uint16_t>(value >> 48); }

  Lc0Header* header() const { return reinterpret_cast<Lc0Header*>(file_.data()); }
  void Setup() {
    filter_ = reinterpret_cast<std::atomic<std::uint64_t>*>(file_.data() + sizeof(Lc0Header));
    filter_mask_ = header()->filter_mask;
    buckets_ = reinterpret_cast<Bucket*>(file_.data() + sizeof(Lc0Header) + (filter_mask_ + 1) / 8);
    count_ = header()->bucket_count;
  }
  void ClearFilter() {
    for (std::uint64_t i = 0; i <= filter_mask_ / 64; ++i) filter_[i].store(0, std::memory_order_relaxed);
    filter_used_ = 0;
  }

  SharedFile file_;
  Bucket* buckets_ = nullptr;
  std::uint64_t count_ = 0;
  std::atomic<std::uint64_t>* filter_ = nullptr;
  std::uint64_t filter_mask_ = 0;
  std::atomic<std::uint64_t> filter_used_ = 0;
};

}  // namespace duo

#endif  // DUO_H_INCLUDED
