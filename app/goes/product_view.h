// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The product list and viewer shared by the geostationary weather satellites (GOES, Elektro-L, FengYun): the list on the right; the selected
// product as an image that grows as its lines arrive, or as its text; Save, Save automatically and the pictures handed to the gallery.
#pragma once
#include "app.h"
#include "dect2/goes/goes_tel.h"
#include <cstdint>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace gfx { class Image; }

namespace productview {

using dect2::goes::Product;
using Products = std::vector<std::shared_ptr<Product>>;   // newest first

// What differs from one satellite family to the next
struct Source {
    std::string key;            // the start of the setting names and of the cached picture's name
    std::string folder;         // in the data folder; also the start of the name of a product that has none
    std::string widgetPrefix;   // the start of the widget ids (ImGui keeps scroll positions by them)
    const char* galleryName;
    const char* saveTip;
    const char* autoSaveTip;
    bool noaaFiles;             // products can be NOAA files: JPEG or GIF pictures and EMWIN text
    bool cropToReceived;        // an unfinished picture is shown only as far as its lines came
};

class View {
public:
    explicit View(Source source) : src_(std::move(source)) {}

    void loadSettings();
    void saveNew(const Products& products);      // every product completed since the last call, when "Save automatically" is on
    void publishNew(const Products& products);   // finished pictures, to the gallery (Decode > Recordings > Images)

    // The controls above the product. toolbar() returns the product to show (null: none); the caller may add its own controls before
    // toolbarEnd(), which returns true when Clear was pressed: the caller then clears the receiver's products.
    std::shared_ptr<Product> toolbar(const Products& products, bool on);
    bool toolbarEnd();
    void show(App& a, const Product& p, void (*aboveText)(const std::string& text) = nullptr);
    void list(const Products& products);

    std::string msg;   // the line under the controls

private:
    std::string widgetId(const char* part) const;
    bool isImage(const Product& p) const;
    bool isText(const Product& p) const;
    bool passes(const Product& p) const;
    std::shared_ptr<Product> selected(const Products& products) const;
    bool saveProduct(const Product& p, std::string& where);
    void upload(const Product& p);

    const Source src_;
    bool autoSave_ = true;
    int filter_ = 0;
    bool follow_ = true;   // show the newest image as it comes
    uint64_t selId_ = 0;
    std::set<uint64_t> saved_, published_;
    // the texture of the shown product
    gfx::Image* tex_ = nullptr;
    uint64_t texId_ = 0, texVersion_ = 0;
    int texW_ = 0, texH_ = 0;
    double texTime_ = 0;
    bool texFailed_ = false;
};

} // namespace productview
