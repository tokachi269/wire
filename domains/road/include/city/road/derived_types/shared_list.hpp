#pragma once

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <memory>
#include <utility>
#include <vector>

namespace city::road {

// Read-only items that successive generations share. Two lists holding the same
// pointer hold the same content, so an unchanged item is told apart without
// comparing it.
template <typename T>
class SharedList {
public:
  class const_iterator {
  public:
    using iterator_category = std::random_access_iterator_tag;
    using value_type = T;
    using difference_type = std::ptrdiff_t;
    using pointer = const T*;
    using reference = const T&;

    const_iterator() = default;
    explicit const_iterator(const std::shared_ptr<const T>* at) : at_(at) {}

    reference operator*() const { return **at_; }
    pointer operator->() const { return at_->get(); }
    reference operator[](difference_type offset) const { return *at_[offset]; }
    const_iterator& operator++() { ++at_; return *this; }
    const_iterator operator++(int) { return const_iterator(at_++); }
    const_iterator& operator--() { --at_; return *this; }
    const_iterator operator--(int) { return const_iterator(at_--); }
    const_iterator& operator+=(difference_type offset) { at_ += offset; return *this; }
    const_iterator& operator-=(difference_type offset) { at_ -= offset; return *this; }
    friend const_iterator operator+(const_iterator it, difference_type offset) { return it += offset; }
    friend const_iterator operator+(difference_type offset, const_iterator it) { return it += offset; }
    friend const_iterator operator-(const_iterator it, difference_type offset) { return it -= offset; }
    friend difference_type operator-(const_iterator a, const_iterator b) { return a.at_ - b.at_; }
    auto operator<=>(const const_iterator&) const = default;

  private:
    const std::shared_ptr<const T>* at_ = nullptr;
  };
  using value_type = T;
  using iterator = const_iterator;

  [[nodiscard]] const_iterator begin() const { return const_iterator(items_.data()); }
  [[nodiscard]] const_iterator end() const { return const_iterator(items_.data() + items_.size()); }
  [[nodiscard]] std::size_t size() const { return items_.size(); }
  [[nodiscard]] bool empty() const { return items_.empty(); }
  [[nodiscard]] const T& operator[](std::size_t index) const { return *items_[index]; }
  [[nodiscard]] const T& front() const { return *items_.front(); }
  [[nodiscard]] const T& back() const { return *items_.back(); }
  [[nodiscard]] const std::vector<std::shared_ptr<const T>>& shared() const { return items_; }

  bool operator==(const SharedList& other) const {
    return std::equal(items_.begin(), items_.end(), other.items_.begin(), other.items_.end(),
                      [](const auto& a, const auto& b) { return a == b || *a == *b; });
  }

  void push_back(std::shared_ptr<const T> item) { items_.push_back(std::move(item)); }
  void push_back(T item) { items_.push_back(std::make_shared<const T>(std::move(item))); }

private:
  std::vector<std::shared_ptr<const T>> items_{};
};

} // namespace city::road
