#pragma once

#include "city/road/keyed_rows.hpp"

#include <algorithm>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <vector>

namespace city::road {

// Whose generation made something: a segment, the connection at a node, or an area.
struct PartOwner {
  enum class Kind { kSegment, kConnection, kArea };
  Kind kind = Kind::kSegment;
  std::uint64_t id = 0;

  auto operator<=>(const PartOwner&) const = default;
};

// Read-only items kept by the part that made them. Successive generations share
// the parts they did not make again.
template <typename T>
class SharedList {
public:
  struct Part {
    PartOwner key{};
    std::shared_ptr<const T> items{};
    std::size_t count = 0;

    [[nodiscard]] const T* begin() const { return items.get(); }
    [[nodiscard]] const T* end() const { return items.get() + count; }
    bool operator==(const Part& other) const {
      return key == other.key && count == other.count &&
             (items == other.items || std::equal(begin(), end(), other.begin()));
    }
  };
  using Parts = KeyedRows<Part, ByKey>;

  class const_iterator {
  public:
    using iterator_category = std::forward_iterator_tag;
    using value_type = T;
    using difference_type = std::ptrdiff_t;
    using pointer = const T*;
    using reference = const T&;

    const_iterator() = default;
    explicit const_iterator(typename Parts::const_iterator part) : part_(part) {}

    reference operator*() const { return part_->items.get()[place_]; }
    pointer operator->() const { return &**this; }
    const_iterator& operator++() {
      if (++place_ == part_->count) {
        ++part_;
        place_ = 0;
      }
      return *this;
    }
    const_iterator operator++(int) { auto old = *this; ++*this; return old; }
    bool operator==(const const_iterator&) const = default;

  private:
    typename Parts::const_iterator part_{};
    std::size_t place_ = 0;
  };
  using value_type = T;
  using iterator = const_iterator;

  [[nodiscard]] const_iterator begin() const { return const_iterator(parts_.begin()); }
  [[nodiscard]] const_iterator end() const { return const_iterator(parts_.end()); }
  [[nodiscard]] std::size_t size() const { return size_; }
  [[nodiscard]] bool empty() const { return size_ == 0; }
  [[nodiscard]] const T& operator[](std::size_t index) const {
    return *std::next(begin(), static_cast<std::ptrdiff_t>(index));
  }
  [[nodiscard]] const T& front() const { return *begin(); }
  [[nodiscard]] const T& back() const { return *(parts_.back().end() - 1); }

  [[nodiscard]] const Parts& parts() const { return parts_; }
  // What one owner made, or null.
  [[nodiscard]] const Part* of(PartOwner owner) const { return parts_.find(owner); }

  // The items live as long as `keeper`. None at all leaves no part.
  void put(PartOwner owner, const std::shared_ptr<const void>& keeper, const T* items, std::size_t count) {
    erase(owner);
    if (count == 0) return;
    parts_.insert(Part{owner, std::shared_ptr<const T>(keeper, items), count});
    size_ += count;
  }
  void put(PartOwner owner, std::vector<T> items) {
    const auto kept = std::make_shared<const std::vector<T>>(std::move(items));
    put(owner, kept, kept->data(), kept->size());
  }
  void erase(PartOwner owner) {
    if (const Part* part = parts_.find(owner)) {
      size_ -= part->count;
      parts_.erase(owner);
    }
  }

  bool operator==(const SharedList& other) const { return parts_ == other.parts_; }

private:
  Parts parts_{};
  std::size_t size_ = 0;
};

} // namespace city::road
