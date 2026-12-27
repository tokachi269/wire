#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <iterator>
#include <memory>
#include <type_traits>
#include <unordered_map>
#include <vector>
#include <utility>
#include <stdexcept>

namespace city::wire {

// Versions share the directory as well as its pages. A writable reference
// detaches its page before exposing the value to the edit.
struct PageCopies {
  std::size_t bytes = 0;
  std::size_t records = 0;
};
inline thread_local PageCopies page_copies{};

template<class T>
T& writable(std::shared_ptr<T>& storage) {
  if (!storage) storage = std::make_shared<T>();
  else if (storage.use_count() > 1) {
    storage = std::make_shared<T>(*storage);
    page_copies.bytes += sizeof(T);
  }
  return *storage;
}

template<class T> class EditRows {
  static constexpr std::size_t width = std::clamp<std::size_t>(1024 / sizeof(T), 2, 64);
  using Page = std::vector<T>;
  using Group = std::array<std::shared_ptr<Page>, 32>;
  using Directory = std::vector<std::shared_ptr<Group>>;
  std::shared_ptr<Directory> pages_;
  std::size_t count_ = 0;

  Page& write_page(std::size_t i) {
    if (pages_.use_count() > 1) page_copies.bytes += pages_->size() * sizeof(std::shared_ptr<Group>);
    auto& pages = writable(pages_);
    if (i / 32 == pages.size()) pages.emplace_back();
    auto& page = writable(pages[i / 32])[i % 32];
    if (page.use_count() > 1) {
      page_copies.records += page->size();
      page_copies.bytes += page->size() * sizeof(T);
    }
    return writable(page);
  }

  template<class Owner> struct Cursor {
    using iterator_category = std::random_access_iterator_tag;
    using value_type = T;
    using difference_type = std::ptrdiff_t;
    using pointer = std::conditional_t<std::is_const_v<Owner>, const T*, T*>;
    using reference = std::conditional_t<std::is_const_v<Owner>, const T&, T&>;
    Owner* owner{};
    difference_type index{};
    reference operator*() const { return (*owner)[index]; }
    pointer operator->() const { return &**this; }
    reference operator[](difference_type n) const { return *(*this + n); }
    Cursor& operator++() { ++index; return *this; }
    Cursor& operator--() { --index; return *this; }
    Cursor operator++(int) { auto old = *this; ++*this; return old; }
    Cursor operator--(int) { auto old = *this; --*this; return old; }
    Cursor& operator+=(difference_type n) { index += n; return *this; }
    Cursor& operator-=(difference_type n) { index -= n; return *this; }
    Cursor operator+(difference_type n) const { return {owner, index + n}; }
    friend Cursor operator+(difference_type n, Cursor it) { return it + n; }
    Cursor operator-(difference_type n) const { return {owner, index - n}; }
    difference_type operator-(Cursor other) const { return index - other.index; }
    auto operator<=>(const Cursor&) const = default;
  };

public:
  EditRows() = default;
  EditRows(const EditRows&) = default;
  EditRows& operator=(const EditRows&) = default;
  EditRows(EditRows&& other) noexcept
      : pages_(std::move(other.pages_)), count_(std::exchange(other.count_, 0)) {}
  EditRows& operator=(EditRows&& other) noexcept {
    pages_ = std::move(other.pages_);
    count_ = std::exchange(other.count_, 0);
    return *this;
  }

  using value_type = T;
  using iterator = Cursor<EditRows>;
  using const_iterator = Cursor<const EditRows>;
  std::size_t size() const { return count_; }
  bool empty() const { return !count_; }
  const T& operator[](std::size_t i) const {
    const auto& group = *(*pages_)[i / width / 32];
    return (*group[i / width % 32])[i % width];
  }
  T& operator[](std::size_t i) { return write_page(i / width)[i % width]; }
  T& front() { return (*this)[0]; }
  const T& front() const { return (*this)[0]; }
  T& back() { return (*this)[count_ - 1]; }
  const T& back() const { return (*this)[count_ - 1]; }
  iterator begin() { return {this, 0}; }
  iterator end() { return {this, static_cast<std::ptrdiff_t>(count_)}; }
  const_iterator begin() const { return {this, 0}; }
  const_iterator end() const { return {this, static_cast<std::ptrdiff_t>(count_)}; }
  bool operator==(const EditRows& other) const {
    return size() == other.size() && std::equal(begin(), end(), other.begin());
  }
  // The rows of every page that is not the very one `before` holds, so what
  // changed between two versions is found without reading what did not.
  template<class Visit> void for_each_changed(const EditRows& before, Visit visit) const {
    if (!pages_ || pages_ == before.pages_) return;
    for (std::size_t g = 0; g < pages_->size(); ++g) {
      const auto& group = (*pages_)[g];
      const auto old = before.pages_ && g < before.pages_->size() ? (*before.pages_)[g] : nullptr;
      if (!group || group == old) continue;
      for (std::size_t p = 0; p < group->size(); ++p) {
        const auto& page = (*group)[p];
        if (!page || (old && (*old)[p] == page)) continue;
        for (const T& row : *page) visit(row);
      }
    }
  }
  void reserve(std::size_t n) { writable(pages_).reserve((n + width * 32 - 1) / (width * 32)); }
  void clear() { pages_.reset(); count_ = 0; }
  void push_back(T item) {
    auto& page = write_page(count_ / width);
    if (page.empty()) page.reserve(width);
    page.push_back(std::move(item));
    ++count_;
  }
  void pop_back() {
    write_page((count_ - 1) / width).pop_back();
    --count_;
    if (count_ % (width * 32) == 0) pages_->pop_back();
  }
  void resize(std::size_t n) {
    while (count_ > n) pop_back();
    while (count_ < n) push_back(T{});
  }
  iterator erase(iterator first, iterator last) {
    if (first != last) {
      std::move(last, end(), first);
      resize(count_ - (last - first));
    }
    return first;
  }
  iterator erase(iterator it) { return erase(it, it + 1); }
  template<class Input> void insert(iterator pos, Input first, Input last) {
    auto old = end();
    for (; first != last; ++first) push_back(*first);
    std::rotate(pos, old, end());
  }
};

// Hash partitions keep individual index and cache writes independent. Empty
// partitions share no allocations. Iteration visits only populated buckets.
template<class K, class V, class Hash = std::hash<K>> class EditMap {
  using Bucket = std::unordered_map<K, V, Hash>;
  // Wide enough that a bucket stays a few records in a world of thousands of
  // poles: an edit copies whole buckets, and history keeps every copy.
  static constexpr std::size_t fan = 128;
  using Group = std::array<std::shared_ptr<Bucket>, fan>;
  using Directory = std::array<std::shared_ptr<Group>, fan>;
  std::shared_ptr<Directory> pages_;
  std::size_t count_ = 0;
  static constexpr std::size_t limit = fan * fan;
  static std::size_t slot(const K& key) {
    // Ids are handed out in order, so one edit's records share a few groups
    // instead of detaching every group there is.
    if constexpr (std::is_same_v<K, std::uint64_t>) return static_cast<std::size_t>(key % limit);
    auto h = Hash{}(key);
    return (h ^ (h >> 16)) % limit;
  }
  const Bucket* read(std::size_t i) const {
    if (!pages_ || !(*pages_)[i / fan]) return nullptr;
    return (*(*pages_)[i / fan])[i % fan].get();
  }
  Bucket& write(std::size_t i) {
    auto& bucket = writable(writable(pages_)[i / fan])[i % fan];
    if (bucket.use_count() > 1) {
      page_copies.records += bucket->size();
      page_copies.bytes += bucket->size() * sizeof(typename Bucket::value_type);
    }
    return writable(bucket);
  }
  template<class Owner> struct Cursor {
    using iterator_category = std::forward_iterator_tag;
    using value_type = typename Bucket::value_type;
    using difference_type = std::ptrdiff_t;
    using pointer = std::conditional_t<std::is_const_v<Owner>, const value_type*, value_type*>;
    using reference = std::conditional_t<std::is_const_v<Owner>, const value_type&, value_type&>;
    using Inner = std::conditional_t<std::is_const_v<Owner>, typename Bucket::const_iterator, typename Bucket::iterator>;
    Owner* owner{};
    std::size_t index = limit;
    Inner it{};
    reference operator*() const { return *it; }
    pointer operator->() const { return &*it; }
    bool operator==(const Cursor& b) const { return index == b.index && (index == limit || it == b.it); }
    void advance() {
      while (index < limit) {
        if (!owner->pages_) { index = limit; break; }
        if (!(*owner->pages_)[index / fan]) { index += fan; continue; }
        if (const auto* bucket = owner->read(index); bucket && !bucket->empty()) {
          if constexpr (std::is_const_v<Owner>) it = bucket->begin();
          else it = owner->write(index).begin();
          break;
        }
        ++index;
      }
    }
    Cursor& operator++() {
      if (++it == owner->read(index)->end()) { ++index; advance(); }
      return *this;
    }
    Cursor operator++(int) { auto old = *this; ++*this; return old; }
  };
public:
  EditMap() = default;
  EditMap(const EditMap&) = default;
  EditMap& operator=(const EditMap&) = default;
  EditMap(EditMap&& other) noexcept
      : pages_(std::move(other.pages_)), count_(std::exchange(other.count_, 0)) {}
  EditMap& operator=(EditMap&& other) noexcept {
    pages_ = std::move(other.pages_);
    count_ = std::exchange(other.count_, 0);
    return *this;
  }

  using key_type = K;
  using mapped_type = V;
  using value_type = typename Bucket::value_type;
  using iterator = Cursor<EditMap>;
  using const_iterator = Cursor<const EditMap>;
  std::size_t size() const { return count_; }
  bool empty() const { return !count_; }
  void clear() { pages_.reset(); count_ = 0; }
  iterator begin() { iterator it{this, 0}; it.advance(); return it; }
  const_iterator begin() const { const_iterator it{this, 0}; it.advance(); return it; }
  iterator end() { return {this}; }
  const_iterator end() const { return {this}; }
  bool contains(const K& key) const {
    const auto* bucket = read(slot(key));
    return bucket && bucket->contains(key);
  }
  const_iterator find(const K& key) const {
    const auto i = slot(key);
    const auto* bucket = read(i);
    if (!bucket) return end();
    auto it = bucket->find(key);
    return it == bucket->end() ? end() : const_iterator{this, i, it};
  }
  iterator find(const K& key) {
    if (!contains(key)) return end();
    const auto i = slot(key);
    return {this, i, write(i).find(key)};
  }
  template<class... Args> std::pair<iterator, bool> emplace(const K& key, Args&&... args) {
    const auto i = slot(key);
    auto [it, added] = write(i).try_emplace(key, std::forward<Args>(args)...);
    count_ += added;
    return {{this, i, it}, added};
  }
  V& operator[](const K& key) { return emplace(key).first->second; }
  const V& at(const K& key) const {
    const auto* bucket = read(slot(key));
    if (!bucket) throw std::out_of_range("edit map key");
    return bucket->at(key);
  }
  V& at(const K& key) { return write(slot(key)).at(key); }
  std::size_t erase(const K& key) {
    if (!contains(key)) return 0;
    --count_;
    return write(slot(key)).erase(key);
  }
  iterator erase(iterator pos) {
    auto next = pos;
    ++next;
    erase(pos->first);
    return next;
  }
};

} // namespace city::wire
