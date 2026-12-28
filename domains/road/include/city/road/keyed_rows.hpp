#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

namespace city::road {

// Rows in the order of their keys, in chunks that copies share. Writing copies
// only the chunk written to, so versions of a large table cost what changed.
template <typename T, typename KeyOf>
class KeyedRows {
public:
  using Key = std::decay_t<std::invoke_result_t<KeyOf, const T&>>;
  using value_type = T;

  class const_iterator {
  public:
    using iterator_category = std::random_access_iterator_tag;
    using value_type = T;
    using difference_type = std::ptrdiff_t;
    using pointer = const T*;
    using reference = const T&;

    const_iterator() = default;
    const_iterator(const KeyedRows* owner, std::size_t chunk, std::size_t place)
        : owner_(owner), chunk_(chunk), place_(place) {}

    reference operator*() const { return (*owner_->directory_->chunks[chunk_])[place_]; }
    pointer operator->() const { return &**this; }
    reference operator[](difference_type offset) const { return *(*this + offset); }
    const_iterator& operator++() {
      if (++place_ == owner_->directory_->chunks[chunk_]->size()) {
        ++chunk_;
        place_ = 0;
      }
      return *this;
    }
    const_iterator& operator--() {
      if (place_ == 0) place_ = owner_->directory_->chunks[--chunk_]->size();
      --place_;
      return *this;
    }
    const_iterator operator++(int) { auto old = *this; ++*this; return old; }
    const_iterator operator--(int) { auto old = *this; --*this; return old; }
    const_iterator& operator+=(difference_type offset) {
      return *this = owner_->at_index(static_cast<std::size_t>(index() + offset));
    }
    const_iterator& operator-=(difference_type offset) { return *this += -offset; }
    friend const_iterator operator+(const_iterator it, difference_type offset) { return it += offset; }
    friend const_iterator operator+(difference_type offset, const_iterator it) { return it += offset; }
    friend const_iterator operator-(const_iterator it, difference_type offset) { return it -= offset; }
    friend difference_type operator-(const_iterator a, const_iterator b) { return a.index() - b.index(); }
    bool operator==(const const_iterator& other) const {
      return chunk_ == other.chunk_ && place_ == other.place_;
    }
    auto operator<=>(const const_iterator& other) const { return index() <=> other.index(); }

  private:
    friend class KeyedRows;
    [[nodiscard]] difference_type index() const {
      if (owner_ == nullptr || owner_->directory_ == nullptr) return 0;
      return static_cast<difference_type>(owner_->directory_->starts[chunk_] + place_);
    }
    const KeyedRows* owner_ = nullptr;
    std::size_t chunk_ = 0;
    std::size_t place_ = 0;
  };
  using iterator = const_iterator;

  [[nodiscard]] std::size_t size() const { return directory_ == nullptr ? 0 : directory_->starts.back(); }
  [[nodiscard]] bool empty() const { return size() == 0; }
  [[nodiscard]] const_iterator begin() const { return {this, 0, 0}; }
  [[nodiscard]] const_iterator end() const {
    return {this, directory_ == nullptr ? 0 : directory_->chunks.size(), 0};
  }
  [[nodiscard]] const T& operator[](std::size_t index) const { return *at_index(index); }
  [[nodiscard]] const T& front() const { return directory_->chunks.front()->front(); }
  [[nodiscard]] const T& back() const { return directory_->chunks.back()->back(); }

  // The first row whose key is not below `key`.
  [[nodiscard]] const_iterator lower_bound(const Key& key) const {
    if (empty()) return end();
    const std::size_t chunk = chunk_for(key);
    const std::vector<T>& rows = *directory_->chunks[chunk];
    const std::size_t place = place_in(rows, key);
    return place == rows.size() ? const_iterator{this, chunk + 1, 0} : const_iterator{this, chunk, place};
  }
  [[nodiscard]] const T* find(const Key& key) const {
    if (empty()) return nullptr;
    const std::vector<T>& rows = *directory_->chunks[chunk_for(key)];
    const std::size_t place = place_in(rows, key);
    return place != rows.size() && !(key < KeyOf{}(rows[place])) ? &rows[place] : nullptr;
  }
  [[nodiscard]] bool contains(const Key& key) const { return find(key) != nullptr; }

  // False, with nothing changed, where the key is taken.
  bool insert(T row) {
    const Key key = KeyOf{}(row);
    if (find(key) != nullptr) return false;
    Directory& directory = write();
    if (directory.chunks.empty()) {
      directory.chunks.push_back(std::make_shared<std::vector<T>>());
      directory.chunks.back()->push_back(std::move(row));
      directory.starts = {0, 1};
      return true;
    }
    const std::size_t chunk = chunk_for(key);
    std::vector<T>& rows = write(chunk);
    const std::size_t place = place_in(rows, key);
    rows.insert(rows.begin() + static_cast<std::ptrdiff_t>(place), std::move(row));
    if (rows.size() > kChunkRows) {
      // Ids are handed out upwards, so rows added at the end leave full chunks.
      const bool at_end = chunk + 1 == directory.chunks.size() && place + 1 == rows.size();
      const std::size_t kept = at_end ? kChunkRows : rows.size() / 2;
      auto rest = std::make_shared<std::vector<T>>(
          std::make_move_iterator(rows.begin() + static_cast<std::ptrdiff_t>(kept)),
          std::make_move_iterator(rows.end()));
      rows.resize(kept);
      directory.chunks.insert(directory.chunks.begin() + static_cast<std::ptrdiff_t>(chunk) + 1, std::move(rest));
    }
    count_from(chunk);
    return true;
  }
  bool replace(T row) {
    const Key key = KeyOf{}(row);
    if (find(key) == nullptr) return false;
    write();
    std::vector<T>& rows = write(chunk_for(key));
    rows[place_in(rows, key)] = std::move(row);
    return true;
  }
  void put(T row) {
    if (contains(KeyOf{}(row))) {
      replace(std::move(row));
    } else {
      insert(std::move(row));
    }
  }
  bool erase(const Key& key) {
    if (find(key) == nullptr) return false;
    Directory& directory = write();
    const std::size_t chunk = chunk_for(key);
    std::vector<T>& rows = write(chunk);
    rows.erase(rows.begin() + static_cast<std::ptrdiff_t>(place_in(rows, key)));
    if (rows.empty()) directory.chunks.erase(directory.chunks.begin() + static_cast<std::ptrdiff_t>(chunk));
    count_from(chunk);
    if (directory.chunks.empty()) directory_.reset();
    return true;
  }

  // Calls visit(before, now) for each row that is new, gone or different; the
  // missing side is null. Chunks both versions share are not read.
  template <typename Visit>
  void for_each_change(const KeyedRows& before, Visit visit) const {
    if (directory_ == before.directory_) return;
    const_iterator old_at = before.begin();
    const_iterator now_at = begin();
    const const_iterator old_end = before.end();
    const const_iterator now_end = end();
    while (old_at != old_end || now_at != now_end) {
      if (old_at != old_end && now_at != now_end) {
        if (old_at.place_ == 0 && now_at.place_ == 0 &&
            before.directory_->chunks[old_at.chunk_] == directory_->chunks[now_at.chunk_]) {
          ++old_at.chunk_;
          ++now_at.chunk_;
          continue;
        }
        const Key old_key = KeyOf{}(*old_at);
        const Key now_key = KeyOf{}(*now_at);
        if (!(old_key < now_key) && !(now_key < old_key)) {
          if (!(*old_at == *now_at)) visit(&*old_at, &*now_at);
          ++old_at;
          ++now_at;
          continue;
        }
        if (old_key < now_key) {
          visit(&*old_at, static_cast<const T*>(nullptr));
          ++old_at;
        } else {
          visit(static_cast<const T*>(nullptr), &*now_at);
          ++now_at;
        }
      } else if (old_at != old_end) {
        visit(&*old_at, static_cast<const T*>(nullptr));
        ++old_at;
      } else {
        visit(static_cast<const T*>(nullptr), &*now_at);
        ++now_at;
      }
    }
  }

  bool operator==(const KeyedRows& other) const {
    if (size() != other.size()) return false;
    bool same = true;
    for_each_change(other, [&same](const T*, const T*) { same = false; });
    return same;
  }

private:
  static constexpr std::size_t kChunkRows = 64;
  struct Directory {
    std::vector<std::shared_ptr<std::vector<T>>> chunks{};
    // How many rows come before each chunk, and in all.
    std::vector<std::size_t> starts{0};
  };

  Directory& write() {
    if (directory_ == nullptr) {
      directory_ = std::make_shared<Directory>();
    } else if (directory_.use_count() > 1) {
      directory_ = std::make_shared<Directory>(*directory_);
    }
    return *directory_;
  }
  std::vector<T>& write(std::size_t chunk) {
    std::shared_ptr<std::vector<T>>& rows = directory_->chunks[chunk];
    if (rows.use_count() > 1) rows = std::make_shared<std::vector<T>>(*rows);
    return *rows;
  }
  void count_from(std::size_t chunk) {
    Directory& directory = *directory_;
    directory.starts.resize(directory.chunks.size() + 1);
    for (std::size_t index = chunk; index < directory.chunks.size(); ++index)
      directory.starts[index + 1] = directory.starts[index] + directory.chunks[index]->size();
  }
  [[nodiscard]] std::size_t chunk_for(const Key& key) const {
    const auto& chunks = directory_->chunks;
    const auto after = std::upper_bound(chunks.begin(), chunks.end(), key,
                                        [](const Key& wanted, const auto& rows) {
                                          return wanted < KeyOf{}(rows->front());
                                        });
    return after == chunks.begin() ? 0 : static_cast<std::size_t>(after - chunks.begin()) - 1;
  }
  [[nodiscard]] static std::size_t place_in(const std::vector<T>& rows, const Key& key) {
    return static_cast<std::size_t>(
        std::lower_bound(rows.begin(), rows.end(), key,
                         [](const T& row, const Key& wanted) { return KeyOf{}(row) < wanted; }) -
        rows.begin());
  }
  [[nodiscard]] const_iterator at_index(std::size_t index) const {
    if (index >= size()) return end();
    const auto& starts = directory_->starts;
    const auto after = std::upper_bound(starts.begin(), starts.end(), index);
    const auto chunk = static_cast<std::size_t>(after - starts.begin()) - 1;
    return {this, chunk, index - starts[chunk]};
  }

  std::shared_ptr<Directory> directory_{};
};

struct ById {
  template <typename T>
  [[nodiscard]] std::uint64_t operator()(const T& row) const { return row.id; }
};
struct ByKey {
  template <typename T>
  [[nodiscard]] const auto& operator()(const T& row) const { return row.key; }
};

// Rows that can also be found by the ids they refer to. `RefsOf` hands each of
// those ids to the visitor it is given.
template <typename T, typename KeyOf, typename RefsOf>
class LinkedRows {
  using Rows = KeyedRows<T, KeyOf>;

public:
  using Key = typename Rows::Key;
  using value_type = T;
  using const_iterator = typename Rows::const_iterator;
  using iterator = const_iterator;

  [[nodiscard]] std::size_t size() const { return rows_.size(); }
  [[nodiscard]] bool empty() const { return rows_.empty(); }
  [[nodiscard]] const_iterator begin() const { return rows_.begin(); }
  [[nodiscard]] const_iterator end() const { return rows_.end(); }
  [[nodiscard]] const T& operator[](std::size_t index) const { return rows_[index]; }
  [[nodiscard]] const T& front() const { return rows_.front(); }
  [[nodiscard]] const T& back() const { return rows_.back(); }
  [[nodiscard]] const T* find(const Key& key) const { return rows_.find(key); }
  [[nodiscard]] bool contains(const Key& key) const { return rows_.contains(key); }

  // In the order of their keys, each once.
  [[nodiscard]] std::vector<const T*> referring(std::uint64_t id) const {
    std::vector<const T*> found{};
    visit_links(id, [&](const Key& key) { found.push_back(rows_.find(key)); });
    return found;
  }
  [[nodiscard]] std::size_t count_referring(std::uint64_t id) const {
    std::size_t count = 0;
    visit_links(id, [&count](const Key&) { ++count; });
    return count;
  }

  bool insert(T row) {
    if (rows_.contains(KeyOf{}(row))) return false;
    link(row);
    return rows_.insert(std::move(row));
  }
  bool replace(T row) {
    const T* before = rows_.find(KeyOf{}(row));
    if (before == nullptr) return false;
    if (refs_of(*before) != refs_of(row)) {
      unlink(*before);
      link(row);
    }
    return rows_.replace(std::move(row));
  }
  bool erase(const Key& key) {
    const T* before = rows_.find(key);
    if (before == nullptr) return false;
    const Key kept = key;
    unlink(*before);
    return rows_.erase(kept);
  }
  template <typename Visit>
  void for_each_change(const LinkedRows& before, Visit visit) const {
    rows_.for_each_change(before.rows_, visit);
  }
  bool operator==(const LinkedRows& other) const { return rows_ == other.rows_; }

private:
  using Link = std::pair<std::uint64_t, Key>;
  struct Itself {
    [[nodiscard]] const Link& operator()(const Link& link) const { return link; }
  };
  [[nodiscard]] static std::vector<std::uint64_t> refs_of(const T& row) {
    std::vector<std::uint64_t> refs{};
    RefsOf{}(row, [&refs](std::uint64_t id) {
      if (id != 0) refs.push_back(id);
    });
    std::sort(refs.begin(), refs.end());
    refs.erase(std::unique(refs.begin(), refs.end()), refs.end());
    return refs;
  }
  template <typename Visit>
  void visit_links(std::uint64_t id, Visit visit) const {
    for (auto at = links_.lower_bound(Link{id, Key{}}); at != links_.end() && at->first == id; ++at)
      visit(at->second);
  }
  void link(const T& row) {
    for (const std::uint64_t id : refs_of(row)) links_.insert(Link{id, KeyOf{}(row)});
  }
  void unlink(const T& row) {
    for (const std::uint64_t id : refs_of(row)) links_.erase(Link{id, KeyOf{}(row)});
  }

  Rows rows_{};
  KeyedRows<Link, Itself> links_{};
};

} // namespace city::road
