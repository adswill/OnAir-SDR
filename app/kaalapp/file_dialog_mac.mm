// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "file_dialog.h"
#import <Cocoa/Cocoa.h>

namespace kaalapp {

namespace {
NSArray<NSString*>* audioTypes() { return @[ @"wav", @"flac", @"mp3", @"m4a", @"ogg", @"aiff", @"aif" ]; }
}

std::string pickAudioFile() {
    @autoreleasepool {
        NSOpenPanel* p = [NSOpenPanel openPanel];
        p.canChooseFiles = YES;
        p.canChooseDirectories = NO;
        p.allowsMultipleSelection = NO;
        p.message = @"Choose an audio file to transmit";
        p.allowedFileTypes = audioTypes();
        if ([p runModal] != NSModalResponseOK || p.URLs.count == 0) return "";
        const char* s = p.URLs[0].path.UTF8String;
        return s ? s : "";
    }
}

std::vector<std::string> pickAudioFiles() {
    std::vector<std::string> out;
    @autoreleasepool {
        NSOpenPanel* p = [NSOpenPanel openPanel];
        p.canChooseFiles = YES;
        p.canChooseDirectories = NO;
        p.allowsMultipleSelection = YES;
        p.message = @"Choose the songs to add";
        p.allowedFileTypes = audioTypes();
        if ([p runModal] != NSModalResponseOK) return out;
        for (NSURL* u in p.URLs) if (const char* s = u.path.UTF8String) out.push_back(s);
    }
    return out;
}

std::string pickFolder() {
    @autoreleasepool {
        NSOpenPanel* p = [NSOpenPanel openPanel];
        p.canChooseFiles = NO;
        p.canChooseDirectories = YES;
        p.allowsMultipleSelection = NO;
        p.message = @"Choose a folder with songs";
        if ([p runModal] != NSModalResponseOK || p.URLs.count == 0) return "";
        const char* s = p.URLs[0].path.UTF8String;
        return s ? s : "";
    }
}

std::string pickPlaylistToOpen() {
    @autoreleasepool {
        NSOpenPanel* p = [NSOpenPanel openPanel];
        p.canChooseFiles = YES;
        p.canChooseDirectories = NO;
        p.allowsMultipleSelection = NO;
        p.message = @"Open a playlist";
        p.allowedFileTypes = @[ @"m3u8", @"m3u" ];
        if ([p runModal] != NSModalResponseOK || p.URLs.count == 0) return "";
        const char* s = p.URLs[0].path.UTF8String;
        return s ? s : "";
    }
}

std::string pickPlaylistToSave() {
    @autoreleasepool {
        NSSavePanel* p = [NSSavePanel savePanel];
        p.message = @"Save the playlist";
        p.allowedFileTypes = @[ @"m3u8" ];
        p.nameFieldStringValue = @"playlist.m3u8";
        if ([p runModal] != NSModalResponseOK || !p.URL) return "";
        const char* s = p.URL.path.UTF8String;
        return s ? s : "";
    }
}

}  // namespace kaalapp
