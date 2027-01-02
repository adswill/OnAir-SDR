// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Column widths of the data tables (issue #1041). Every table with a header draws it with tablew::headersRow() instead of
// ImGui::TableHeadersRow(): its column edges can then be dragged, and the widths the user dragged are kept per mode and table.
// A table nobody dragged keeps its automatic widths and its look, and nothing is saved for it. Tables without a header are not touched.
#pragma once
#include <string>
#include <vector>

namespace tablew {
void headersRow();                          // in the place of ImGui::TableHeadersRow(), after the TableSetupColumn() calls
void setMode(const std::string& mode);      // every frame, before the tables: the same table has its own widths in each mode
void restore(const std::string& saved);     // the text save() gave, at the start
std::string save();                         // every kept table as one text; empty when no table was dragged
bool takeChanged();                         // true once after the kept widths changed

// "Save this table..." in the right-click menu of every header: the next frame reads the whole table, the rows scrolled out of view too.
// What a table only draws (a level bar, an icon) is no text and stays empty.
struct Read { std::vector<std::string> cols; std::vector<std::vector<std::string>> rows; };
void setSaveLabel(const char* label);       // the menu entry; nullptr: none (kept by pointer, every frame)
bool takeRead(Read& out);                   // true once when a table has been read
void reset();                               // View > Reset layout: every table goes back to its automatic widths
}  // namespace tablew
