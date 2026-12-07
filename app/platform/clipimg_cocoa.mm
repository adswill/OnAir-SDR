// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "clipimg.h"
#import <AppKit/AppKit.h>

namespace plat {

bool clipboardPicture(ClipPicture& out) {
    @autoreleasepool {
        out = ClipPicture();
        NSPasteboard* pb = [NSPasteboard generalPasteboard];
        // a file copied in Finder also carries its icon as a picture, so the file comes first
        NSArray* urls = [pb readObjectsForClasses:@[[NSURL class]] options:@{NSPasteboardURLReadingFileURLsOnlyKey : @YES}];
        if (urls.count > 0) { out.text = [[(NSURL*)urls[0] path] UTF8String]; return true; }
        NSData* d = [pb dataForType:NSPasteboardTypePNG];
        if (!d) {
            NSData* tiff = [pb dataForType:NSPasteboardTypeTIFF];
            if (!tiff) {
                NSImage* im = [[NSImage alloc] initWithPasteboard:pb];
                tiff = [im TIFFRepresentation];
            }
            if (tiff) d = [[NSBitmapImageRep imageRepWithData:tiff] representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
        }
        if (d.length > 0) {
            const uint8_t* p = (const uint8_t*)d.bytes;
            out.bytes.assign(p, p + d.length);
            return true;
        }
        if (NSString* s = [pb stringForType:NSPasteboardTypeString]) out.text = [s UTF8String];
        return !out.text.empty();
    }
}

bool setClipboardPicture(int, int, const std::vector<uint8_t>&, const std::vector<uint8_t>& png) {
    @autoreleasepool {
        if (png.empty()) return false;
        NSPasteboard* pb = [NSPasteboard generalPasteboard];
        [pb clearContents];
        return [pb setData:[NSData dataWithBytes:png.data() length:png.size()] forType:NSPasteboardTypePNG];
    }
}

}  // namespace plat
