#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "city/wire/id.hpp"

namespace city::wire {

class CoreState;

template <typename T>
concept HasObjectId = requires(T value) {
  { value.id } -> std::convertible_to<ObjectId>;
};

// An edit works on a copy of the world, so the id index is a flat table rather
// than a node-per-id map: copying it is one block, not one allocation per item.
template <HasObjectId T> class ObjectStore {
public:
  ObjectStore() = default;
  // A plain copy holds exactly what it copied, so the first insertion into an
  // edit's copy of the world would move the whole store again.
  ObjectStore(const ObjectStore& other) { copy_from(other); }
  ObjectStore& operator=(const ObjectStore& other) {
    if (this != &other) copy_from(other);
    return *this;
  }
  ObjectStore(ObjectStore&&) noexcept = default;
  ObjectStore& operator=(ObjectStore&&) noexcept = default;
  ~ObjectStore() = default;

  [[nodiscard]] std::size_t size() const { return items_.size(); }

  [[nodiscard]] bool empty() const { return items_.empty(); }

  [[nodiscard]] bool contains(ObjectId id) const { return slot_of(id) != kNoSlot; }

  [[nodiscard]] std::optional<std::size_t> index_of(ObjectId id) const {
    const std::size_t slot = slot_of(id);
    if (slot == kNoSlot) {
      return std::nullopt;
    }
    return table_[slot].index;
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
    const std::size_t slot = slot_of(id);
    return slot == kNoSlot ? nullptr : &items_[table_[slot].index];
  }

  [[nodiscard]] const T* find(ObjectId id) const {
    const std::size_t slot = slot_of(id);
    return slot == kNoSlot ? nullptr : &items_[table_[slot].index];
  }

  T& insert(const T& value) {
    T* held = find(value.id);
    if (held != nullptr) {
      *held = value;
      return *held;
    }
    items_.push_back(value);
    add_slot(value.id, items_.size() - 1);
    return items_.back();
  }

  T& insert(T&& value) {
    const ObjectId id = value.id;
    T* held = find(id);
    if (held != nullptr) {
      *held = std::move(value);
      return *held;
    }
    items_.push_back(std::move(value));
    add_slot(id, items_.size() - 1);
    return items_.back();
  }

  bool remove(ObjectId id) {
    const std::size_t slot = slot_of(id);
    if (slot == kNoSlot) {
      return false;
    }
    const std::size_t remove_index = table_[slot].index;
    const std::size_t last_index = items_.size() - 1;
    erase_slot(slot);
    if (remove_index != last_index) {
      items_[remove_index] = std::move(items_[last_index]);
      const std::size_t moved = slot_of(items_[remove_index].id);
      if (moved != kNoSlot) {
        table_[moved].index = remove_index;
      }
    }
    items_.pop_back();
    return true;
  }

  void clear() {
    items_.clear();
    table_.clear();
  }

  [[nodiscard]] const std::vector<T>& items() const { return items_; }

private:
  struct Slot {
    ObjectId id = kInvalidObjectId;
    std::size_t index = 0;
  };

  static constexpr std::size_t kNoSlot = static_cast<std::size_t>(-1);

  [[nodiscard]] std::vector<T>& items_mutable() { return items_; }

  void copy_from(const ObjectStore& other) {
    items_.clear();
    items_.reserve(other.items_.size() + other.items_.size() / 16 + 64);
    items_.assign(other.items_.begin(), other.items_.end());
    table_ = other.table_;
  }

  friend class CoreState;

  static std::size_t mix(ObjectId id) {
    std::uint64_t value = id + 0x9e3779b97f4a7c15ull;
    value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ull;
    value = (value ^ (value >> 27)) * 0x94d049bb133111ebull;
    return static_cast<std::size_t>(value ^ (value >> 31));
  }

  [[nodiscard]] std::size_t slot_of(ObjectId id) const {
    if (table_.empty() || id == kInvalidObjectId) {
      return kNoSlot;
    }
    const std::size_t mask = table_.size() - 1;
    std::size_t slot = mix(id) & mask;
    while (table_[slot].id != kInvalidObjectId) {
      if (table_[slot].id == id) {
        return slot;
      }
      slot = (slot + 1) & mask;
    }
    return kNoSlot;
  }

  void add_slot(ObjectId id, std::size_t index) {
    if ((items_.size() + 1) * 10 > table_.size() * 7) {
      rehash(table_.empty() ? 16 : table_.size() * 2);
    }
    const std::size_t mask = table_.size() - 1;
    std::size_t slot = mix(id) & mask;
    while (table_[slot].id != kInvalidObjectId) {
      slot = (slot + 1) & mask;
    }
    table_[slot] = Slot{id, index};
  }

  void rehash(std::size_t capacity) {
    std::vector<Slot> next(capacity);
    const std::size_t mask = capacity - 1;
    for (const Slot& held : table_) {
      if (held.id == kInvalidObjectId) {
        continue;
      }
      std::size_t slot = mix(held.id) & mask;
      while (next[slot].id != kInvalidObjectId) {
        slot = (slot + 1) & mask;
      }
      next[slot] = held;
    }
    table_ = std::move(next);
  }

  // Linear probing leaves no gap behind: what follows is pulled back so every
  // run stays reachable from where it hashed.
  void erase_slot(std::size_t slot) {
    const std::size_t mask = table_.size() - 1;
    table_[slot] = Slot{};
    std::size_t hole = slot;
    std::size_t probe = (slot + 1) & mask;
    while (table_[probe].id != kInvalidObjectId) {
      const std::size_t home = mix(table_[probe].id) & mask;
      const bool stays = ((probe - home) & mask) < ((probe - hole) & mask);
      if (!stays) {
        table_[hole] = table_[probe];
        table_[probe] = Slot{};
        hole = probe;
      }
      probe = (probe + 1) & mask;
    }
  }

  std::vector<T> items_;
  std::vector<Slot> table_;
};

} // namespace city::wire
