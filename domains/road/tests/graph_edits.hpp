#pragma once

#include <initializer_list>
#include <utility>

template <typename Rows>
void set_rows(Rows& rows, std::initializer_list<typename Rows::value_type> items) {
  rows = {};
  for (const auto& item : items) rows.insert(item);
}

// Changes one row of a saved table in place of an edit no operation offers.
template <typename Rows, typename Change>
bool change_row(Rows& rows, const typename Rows::Key& key, Change change) {
  const auto* found = rows.find(key);
  if (found == nullptr) return false;
  auto row = *found;
  change(row);
  return rows.replace(std::move(row));
}
