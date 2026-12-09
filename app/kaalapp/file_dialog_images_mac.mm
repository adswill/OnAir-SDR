// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "file_dialog_images.h"
#import <Cocoa/Cocoa.h>

namespace kaalapp {

std::string pickImageFile() {
    @autoreleasepool {
        NSOpenPanel* p = [NSOpenPanel openPanel];
        p.canChooseFiles = YES;
        p.canChooseDirectories = NO;
        p.allowsMultipleSelection = NO;
        p.message = @"Choose a picture for the station";
        p.allowedFileTypes = @[ @"png", @"jpg", @"jpeg", @"bmp", @"gif" ];
        if ([p runModal] != NSModalResponseOK || p.URLs.count == 0) return "";
        const char* s = p.URLs[0].path.UTF8String;
        return s ? s : "";
    }
}

}  // namespace kaalapp
