// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "file_dialog.h"
#import <Cocoa/Cocoa.h>

namespace kaalapp {

std::string pickAudioFile() {
    @autoreleasepool {
        NSOpenPanel* p = [NSOpenPanel openPanel];
        p.canChooseFiles = YES;
        p.canChooseDirectories = NO;
        p.allowsMultipleSelection = NO;
        p.message = @"Choose an audio file to transmit";
        p.allowedFileTypes = @[ @"wav", @"flac", @"mp3", @"m4a", @"ogg", @"aiff", @"aif" ];
        if ([p runModal] != NSModalResponseOK || p.URLs.count == 0) return "";
        const char* s = p.URLs[0].path.UTF8String;
        return s ? s : "";
    }
}

}  // namespace kaalapp
