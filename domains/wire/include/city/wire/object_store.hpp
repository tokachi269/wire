#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "city/wire/id.hpp"
#include "city/wire/edit_pages.hpp"

namespace city::wire {

class CoreState;

template <typename T>
concept HasObjectId = requires(T value) {
  { value.id } -> std::convertible_to<ObjectId>;
};

template <HasObjectId T> class ObjectStore {
public:
  [[nodiscard]] std::size_t size() const { return items_.size(); }

  [[nodiscard]] bool empty() const { return items_.empty(); }

  [[nodiscard]] bool contains(ObjectId id) const { return positions_.contains(id); }

  [[nodiscard]] std::optional<std::size_t> index_of(ObjectId id) const {
    const auto found = positions_.find(id);
    if (found == positions_.end()) return std::nullopt;
    return found->second;
  }

  [[nodiscard]] T* at_index(std::size_t index) {
    if (index >= items_.size()) {
      return nullptr;
    }
    return &items_[index];
  }

  [[nodiscard]] const T* at_index(std::size_t index) const {
    if (index >= items_.size()) {
      return nullptr;
    }
    return &items_[index];
  }

  [[nodiscard]] T* find(ObjectId id) {
    const auto position = index_of(id);
    return position ? &items_[*position] : nullptr;
  }

  [[nodiscard]] const T* find(ObjectId id) const {
    const auto position = index_of(id);
    return position ? &items_[*position] : nullptr;
  }

  T& insert(T value) {
    if (auto* held = find(value.id)) {
      *held = std::move(value);
      return *held;
    }
    positions_[value.id] = items_.size();
    items_.push_back(std::move(value));
    return items_.back();
  }

  bool remove(ObjectId id) {
    const auto position = index_of(id);
    if (!position) return false;
    positions_.erase(id);
    if (*position != items_.size() - 1) {
      items_[*position] = std::move(items_.back());
      positions_[items_[*position].id] = *position;
    }
    items_.pop_back();
    return true;
  }

  void clear() {
    items_.clear();
    positions_.clear();
  }

  [[nodiscard]] const EditRows<T>& items() const { return items_; }

private:
  EditRows<T> items_;
  EditMap<ObjectId, std::size_t> positions_;
};

} // namespace city::wire
