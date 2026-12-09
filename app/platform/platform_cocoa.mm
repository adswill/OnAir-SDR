// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The platform layer for macOS: AppKit dialogs, CoreLocation, ImageIO pictures, NSURLSession web requests and NSUserDefaults settings.
#include "dect2/common/incognito.h"
#include "platform.h"
#include "dect2/net/netgate.h"
#include "datadir_ptr.h"
#include "cjk_order.h"

#import <Cocoa/Cocoa.h>
#import <CoreLocation/CoreLocation.h>
#import <ImageIO/ImageIO.h>

#include <sys/sysctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// ---- position ----

@interface OnAirLocator : NSObject <CLLocationManagerDelegate> {
@public
    CLLocationManager* manager;
    int state;
    double lat, lon, accuracy;
    std::string message;
    CFAbsoluteTime started;
}
@end

static const char* const kLocationDenied = "location access was not allowed (System Settings > Privacy & Security > Location Services)";

@implementation OnAirLocator

- (instancetype)init {
    self = [super init];
    if (self) {
        state = 0;
        lat = lon = accuracy = 0;
        started = 0;
        manager = [[CLLocationManager alloc] init];
        manager.delegate = self;
    }
    return self;
}

- (void)locationManager:(CLLocationManager*)m didUpdateLocations:(NSArray<CLLocation*>*)locations {
    CLLocation* fix = [locations lastObject];
    if (!fix) return;
    lat = fix.coordinate.latitude;
    lon = fix.coordinate.longitude;
    accuracy = fix.horizontalAccuracy;
    state = 2;
    [m stopUpdatingLocation];
}

- (void)locationManager:(CLLocationManager*)m didFailWithError:(NSError*)error {
    if (error.code == kCLErrorLocationUnknown) return;   // no fix yet: keep trying
    state = 3;
    if (error.code == kCLErrorDenied) message = kLocationDenied;
    else message = error.localizedDescription ? std::string([error.localizedDescription UTF8String]) : std::string("the location service failed");
    [m stopUpdatingLocation];
}

- (void)locationManagerDidChangeAuthorization:(CLLocationManager*)m {
    CLAuthorizationStatus status = kCLAuthorizationStatusNotDetermined;
    if (@available(macOS 11.0, *)) {
        status = m.authorizationStatus;
    } else {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
        status = [CLLocationManager authorizationStatus];
#pragma clang diagnostic pop
    }
    if (status == kCLAuthorizationStatusDenied || status == kCLAuthorizationStatusRestricted) {
        state = 3;
        message = kLocationDenied;
        [m stopUpdatingLocation];
    }
}

@end

namespace plat {

namespace {

// ---- text helpers ----

// UTF-8 to NSString; text that is not valid UTF-8 is read as Latin-1. Never nil, so it can go into a dictionary.
NSString* nsText(const std::string& s) {
    NSString* r = [NSString stringWithCString:s.c_str() encoding:NSUTF8StringEncoding];
    if (!r) r = [NSString stringWithCString:s.c_str() encoding:NSISOLatin1StringEncoding];
    return r ? r : @"";
}

std::string utf8Of(NSString* s) {
    const char* c = s ? [s UTF8String] : nullptr;
    return c ? std::string(c) : std::string();
}

std::string envText(const char* name) {
    const char* v = std::getenv(name);
    return v ? v : "";
}

void makeFolder(const std::string& path) {
    [[NSFileManager defaultManager] createDirectoryAtPath:nsText(path) withIntermediateDirectories:YES attributes:nil error:nil];
}

std::string quoted(const std::string& s) {
    std::string out = "'";
    for (const char c : s) {
        if (c == '\'') out += "'\\''";
        else out += c;
    }
    return out + "'";
}

// ---- web requests ----

struct Answer {
    bool done = false;
    bool hasResponse = false;
    long status = 0;
    std::string body;
    bool hasError = false;
    long code = 0;
    std::string description;
};

struct Waiter {
    std::mutex m;
    std::condition_variable cv;
    Answer answer;
};

// Sends the request and waits up to waitSec seconds. False when the wait ran out.
bool sendRequest(NSURLRequest* req, double waitSec, size_t maxBody, Answer& out) {
    auto w = std::make_shared<Waiter>();
    NSURLSessionDataTask* task = [[NSURLSession sharedSession]
        dataTaskWithRequest:req
          completionHandler:^(NSData* data, NSURLResponse* response, NSError* error) {
              std::lock_guard<std::mutex> lock(w->m);
              Answer& a = w->answer;
              if (error) {
                  a.hasError = true;
                  a.code = (long)error.code;
                  a.description = utf8Of(error.localizedDescription);
              }
              if ([response isKindOfClass:[NSHTTPURLResponse class]]) {
                  a.hasResponse = true;
                  a.status = (long)[(NSHTTPURLResponse*)response statusCode];
              }
              if (data) a.body.assign((const char*)[data bytes], std::min((size_t)[data length], maxBody));
              a.done = true;
              w->cv.notify_all();
          }];
    [task resume];
    std::unique_lock<std::mutex> lock(w->m);
    if (!w->cv.wait_for(lock, std::chrono::milliseconds((long long)(waitSec * 1000)), [&] { return w->answer.done; })) {
        [task cancel];
        return false;
    }
    out = w->answer;
    return true;
}

NSMutableURLRequest* makeRequest(const std::string& url, double timeoutSec) {
    NSURL* u = [NSURL URLWithString:nsText(url)];
    if (!u) return nil;
    return [NSMutableURLRequest requestWithURL:u cachePolicy:NSURLRequestReloadIgnoringLocalCacheData timeoutInterval:timeoutSec];
}

void setBody(NSMutableURLRequest* req, const std::string& body) { req.HTTPBody = [NSData dataWithBytes:body.data() length:body.size()]; }

// Adds "Name: value" headers. A header without a colon, or one that starts with it, is skipped, and so is one with a line break when asked.
void addHeaders(NSMutableURLRequest* req, const std::vector<std::string>& headers, bool refuseLineBreaks) {
    for (const std::string& h : headers) {
        if (refuseLineBreaks && h.find_first_of("\r\n") != std::string::npos) continue;
        const size_t colon = h.find(':');
        if (colon == std::string::npos || colon == 0) continue;
        size_t from = colon + 1;
        while (from < h.size() && h[from] == ' ') ++from;
        [req setValue:nsText(h.substr(from)) forHTTPHeaderField:nsText(h.substr(0, colon))];
    }
}

bool postJsonImpl(const std::string& url, const std::string& json, const std::string& userAgent, std::string* reply) {
    if (reply) reply->clear();
    if (!dect2::netgate::urlAllowed(url)) return false;
    NSMutableURLRequest* req = makeRequest(url, 12);
    if (!req) return false;
    req.HTTPMethod = @"POST";
    setBody(req, json);
    [req setValue:@"application/json" forHTTPHeaderField:@"Content-Type"];
    [req setValue:nsText(userAgent) forHTTPHeaderField:@"User-Agent"];
    Answer a;
    if (!sendRequest(req, 13, 65536, a)) return false;
    if (reply) *reply = a.body;
    return !a.hasError && a.hasResponse && a.status >= 200 && a.status < 300;
}

HttpResult incognitoResult() {
    HttpResult r;
    r.net = 2;
    r.detail = "incognito: nothing is sent";
    return r;
}

HttpResult badUrl() {
    HttpResult r;
    r.net = 4;
    r.detail = "bad URL";
    return r;
}

// Fills a result from an answer: the net class by the kind of error, else the HTTP status and body.
HttpResult resultOf(const Answer& a) {
    HttpResult r;
    if (a.hasError) {
        switch (a.code) {
            case NSURLErrorCannotFindHost:
            case NSURLErrorDNSLookupFailed: r.net = 1; break;
            case NSURLErrorNotConnectedToInternet:
            case NSURLErrorCannotConnectToHost:
            case NSURLErrorNetworkConnectionLost: r.net = 2; break;
            case NSURLErrorTimedOut: r.net = 3; break;
            default: r.net = 4; break;
        }
        r.detail = (a.description.empty() ? std::string("network error") : a.description) + " (" + std::to_string(a.code) + ")";
    } else if (!a.hasResponse) {
        r.net = 4;
        r.detail = "no HTTP answer";
    } else {
        r.status = (int)a.status;
        r.body = a.body;
    }
    return r;
}

// ---- settings ----

NSString* prefsDomain() {
    const std::string suite = envText("DECT2_PREFS_SUITE");
    if (!suite.empty()) return nsText(suite);
    NSString* bundle = [[NSBundle mainBundle] bundleIdentifier];
    return bundle ? bundle : [[NSProcessInfo processInfo] processName];
}

class DefaultsPrefs : public Prefs {
public:
    DefaultsPrefs() {
        domain_ = prefsDomain();
        const bool suite = !envText("DECT2_PREFS_SUITE").empty();
        defaults_ = suite ? [[NSUserDefaults alloc] initWithSuiteName:domain_] : [NSUserDefaults standardUserDefaults];
        if (dect2::incognito::active()) {
            memory_ = [NSMutableDictionary dictionary];
            NSDictionary* saved = [defaults_ persistentDomainForName:domain_];
            if (saved) [memory_ addEntriesFromDictionary:saved];
            NSDictionary* args = [defaults_ volatileDomainForName:NSArgumentDomain];
            if (args) [memory_ addEntriesFromDictionary:args];
        }
    }

    bool has(const char* key) override { return get(key) != nil; }
    double getD(const char* key, double def) override {
        id v = get(key);
        return v && [v respondsToSelector:@selector(doubleValue)] ? [v doubleValue] : def;
    }
    long getI(const char* key, long def) override {
        id v = get(key);
        return v && [v respondsToSelector:@selector(integerValue)] ? (long)[v integerValue] : def;
    }
    bool getB(const char* key, bool def) override {
        id v = get(key);
        return v && [v respondsToSelector:@selector(boolValue)] ? (bool)[v boolValue] : def;
    }
    std::string getS(const char* key, const std::string& def) override {
        id v = get(key);
        if ([v isKindOfClass:[NSString class]]) return utf8Of(v);
        if (v && [v respondsToSelector:@selector(stringValue)]) return utf8Of([v stringValue]);
        return def;
    }
    void setD(const char* key, double v) override { put(key, [NSNumber numberWithDouble:v]); }
    void setI(const char* key, long v) override { put(key, [NSNumber numberWithLong:v]); }
    void setB(const char* key, bool v) override { put(key, [NSNumber numberWithBool:v ? YES : NO]); }
    void setS(const char* key, const std::string& v) override { put(key, nsText(v)); }

    std::vector<Channel> getChannels() override {
        std::vector<Channel> out;
        id list = get("channels");
        if (![list isKindOfClass:[NSArray class]]) return out;
        for (id item in (NSArray*)list) {
            if (![item isKindOfClass:[NSDictionary class]]) continue;
            NSDictionary* d = item;
            Channel c;
            c.freqMhz = [d[@"f"] doubleValue];
            if (c.freqMhz <= 0) continue;
            c.bwMhz = [d[@"bw"] doubleValue];
            c.name = utf8Of(d[@"name"]);
            c.mode = utf8Of(d[@"mode"]);
            c.snrDb = (float)[d[@"snr"] doubleValue];
            c.nServices = (int)[d[@"n"] integerValue];
            c.favourite = [d[@"fav"] boolValue];
            out.push_back(c);
        }
        return out;
    }
    void setChannels(const std::vector<Channel>& channels) override {
        NSMutableArray* list = [NSMutableArray array];
        for (const Channel& c : channels) {
            [list addObject:@{
                @"f" : [NSNumber numberWithDouble:c.freqMhz],
                @"bw" : [NSNumber numberWithDouble:c.bwMhz],
                @"name" : nsText(c.name),
                @"mode" : nsText(c.mode),
                @"snr" : [NSNumber numberWithDouble:c.snrDb],
                @"n" : [NSNumber numberWithInt:c.nServices],
                @"fav" : [NSNumber numberWithBool:c.favourite ? YES : NO]
            }];
        }
        put("channels", list);
    }

    std::vector<dect2::backup::PrefItem> dumpAll() override {
        std::vector<dect2::backup::PrefItem> items;
        NSDictionary* all = memory_ ? memory_ : [defaults_ persistentDomainForName:domain_];
        for (id key in all) {
            if (![key isKindOfClass:[NSString class]] || ![(NSString*)key UTF8String]) continue;
            const std::string name = utf8Of(key);
            if (name == "channels") continue;
            id v = all[key];
            if ([v isKindOfClass:[NSString class]]) {
                items.push_back({name, 'S', utf8Of(v)});
            } else if ([v isKindOfClass:[NSNumber class]]) {
                NSNumber* n = v;
                if (CFGetTypeID((__bridge CFTypeRef)n) == CFBooleanGetTypeID()) {
                    items.push_back({name, 'B', [n boolValue] ? "1" : "0"});
                } else if (!strcmp([n objCType], "d") || !strcmp([n objCType], "f")) {
                    char buf[64];
                    std::snprintf(buf, sizeof buf, "%.17g", [n doubleValue]);
                    items.push_back({name, 'D', buf});
                } else {
                    items.push_back({name, 'I', std::to_string([n longLongValue])});
                }
            }
        }
        return items;
    }

    std::string setAside() override {
        if (memory_) {
            [memory_ removeAllObjects];
            return {};
        }
        NSDictionary* old = [defaults_ persistentDomainForName:domain_];
        const std::string folder = utf8Of(NSHomeDirectory()) + "/Library/Logs/OnAir";
        makeFolder(folder);
        const std::string file = folder + "/settings-crashed.plist";
        const BOOL written = [(old ? old : @{}) writeToURL:[NSURL fileURLWithPath:nsText(file)] error:nil];
        [defaults_ removePersistentDomainForName:domain_];
        return written ? file : std::string();
    }

private:
    id get(const char* key) { return memory_ ? [memory_ objectForKey:nsText(key)] : [defaults_ objectForKey:nsText(key)]; }
    void put(const char* key, id value) {
        if (memory_) [memory_ setObject:value forKey:nsText(key)];
        else [defaults_ setObject:value forKey:nsText(key)];
    }

    NSString* domain_ = nil;
    NSUserDefaults* defaults_ = nil;
    NSMutableDictionary* memory_ = nil;
};

OnAirLocator* gLocator = nil;

}  // namespace

// ---- position ----

void locateStart() {
    if (!gLocator) {
        gLocator = [[OnAirLocator alloc] init];
        gLocator->manager.desiredAccuracy = kCLLocationAccuracyHundredMeters;
    }
    gLocator->state = 1;
    gLocator->message.clear();
    gLocator->started = CFAbsoluteTimeGetCurrent();
    if (dect2::netgate::active()) {
        gLocator->message = "off in incognito: finding your position asks Apple's servers";
        gLocator->state = 3;
        return;
    }
    if (![CLLocationManager locationServicesEnabled]) {
        gLocator->message = "location services are switched off";
        gLocator->state = 3;
        return;
    }
    if (@available(macOS 10.15, *)) [gLocator->manager requestWhenInUseAuthorization];
    [gLocator->manager startUpdatingLocation];
}

int locateState(double& lat, double& lon, double& accuracyM, std::string& msg) {
    if (!gLocator || gLocator->state == 0) return 0;
    if (gLocator->state == 1 && CFAbsoluteTimeGetCurrent() - gLocator->started > 20) {
        gLocator->message =
            "no answer from the location service (the program may not be allowed to ask: run it from the app bundle, or enter the position by hand)";
        gLocator->state = 3;
        [gLocator->manager stopUpdatingLocation];
    }
    lat = gLocator->lat;
    lon = gLocator->lon;
    accuracyM = gLocator->accuracy;
    msg = gLocator->message;
    return gLocator->state;
}

// ---- folders ----

std::string cacheDir() {
    std::string dir;
    if (dect2::incognito::active()) {
        dir = dect2::incognito::root() + "/cache";
    } else {
        NSArray* found = NSSearchPathForDirectoriesInDomains(NSCachesDirectory, NSUserDomainMask, YES);
        dir = (found.count ? utf8Of(found[0]) : utf8Of(NSTemporaryDirectory())) + "/OnAir";
    }
    makeFolder(dir);
    return dir;
}

std::string defaultDataDir() {
    if (dect2::incognito::active()) {
        const std::string dir = dect2::incognito::root() + "/data";
        makeFolder(dir);
        return dir;
    }
    NSArray* found = NSSearchPathForDirectoriesInDomains(NSApplicationSupportDirectory, NSUserDomainMask, YES);
    if (!found.count) return cacheDir();
    const std::string dir = utf8Of(found[0]) + "/OnAir";
    makeFolder(dir);
    return dir;
}

std::string dataDir() {
    const std::string forced = envText("DECT2_DATA_DIR");
    if (!forced.empty()) {
        makeFolder(forced);
        return forced;
    }
    const std::string def = defaultDataDir();
    const std::string chosen = readDataDirPointer(def);
    return chosen.empty() ? def : chosen;
}

bool setDataDir(const std::string& path) { return writeDataDirPointer(defaultDataDir(), path); }

// ---- pictures ----

bool decodeImage(const std::string& path, int& w, int& h, std::vector<uint32_t>& rgba) {
    @autoreleasepool {
        CFURLRef url = (__bridge CFURLRef)[NSURL fileURLWithPath:nsText(path)];
        CGImageSourceRef source = CGImageSourceCreateWithURL(url, nullptr);
        if (!source) return false;
        CGImageRef image = CGImageSourceCreateImageAtIndex(source, 0, nullptr);
        if (!image) {
            CFRelease(source);
            return false;
        }
        const size_t iw = CGImageGetWidth(image), ih = CGImageGetHeight(image);
        bool ok = false;
        if (iw > 0 && ih > 0 && iw <= 4096 && ih <= 4096) {
            rgba.assign(iw * ih, 0);
            CGColorSpaceRef space = CGColorSpaceCreateDeviceRGB();
            CGContextRef ctx = CGBitmapContextCreate(rgba.data(), iw, ih, 8, iw * 4, space, kCGImageAlphaPremultipliedLast | kCGBitmapByteOrder32Big);
            if (ctx) {
                CGContextDrawImage(ctx, CGRectMake(0, 0, (CGFloat)iw, (CGFloat)ih), image);
                CGContextRelease(ctx);
                w = (int)iw;
                h = (int)ih;
                ok = true;
            }
            CGColorSpaceRelease(space);
        }
        CGImageRelease(image);
        CFRelease(source);
        return ok;
    }
}

// ---- web requests ----

bool fetchUrl(const std::string& url, const std::string& file, const std::string& userAgent) {
    if (!dect2::netgate::urlAllowed(url)) return false;
    const std::string cmd = "curl -fsSL --max-time 12 -A " + quoted(userAgent) + " -o " + quoted(file) + " " + quoted(url) + " 2>/dev/null";
    const int st = std::system(cmd.c_str());
    return st != -1 && WIFEXITED(st) && WEXITSTATUS(st) == 0;
}

bool postJson(const std::string& url, const std::string& json, const std::string& userAgent) { return postJsonImpl(url, json, userAgent, nullptr); }

bool postJsonReply(const std::string& url, const std::string& json, const std::string& userAgent, std::string& reply) {
    return postJsonImpl(url, json, userAgent, &reply);
}

bool postRequest(const std::string& url, const std::string& body, const std::string& contentType, const std::vector<std::string>& headers,
                 const std::string& userAgent) {
    if (!dect2::netgate::urlAllowed(url)) return false;
    NSMutableURLRequest* req = makeRequest(url, 12);
    if (!req) return false;
    req.HTTPMethod = @"POST";
    setBody(req, body);
    [req setValue:contentType.empty() ? @"application/json" : nsText(contentType) forHTTPHeaderField:@"Content-Type"];
    [req setValue:nsText(userAgent) forHTTPHeaderField:@"User-Agent"];
    addHeaders(req, headers, false);
    Answer a;
    if (!sendRequest(req, 13, 0, a)) return false;
    return !a.hasError && a.hasResponse && a.status >= 200 && a.status < 300;
}

HttpResult httpRequest(const std::string& method, const std::string& url, const std::string& body, const std::string& userAgent, int timeoutSec) {
    if (dect2::incognito::active() || !dect2::netgate::urlAllowed(url)) return incognitoResult();
    const int limit = std::max(1, timeoutSec);
    NSMutableURLRequest* req = makeRequest(url, limit);
    if (!req) return badUrl();
    req.HTTPMethod = nsText(method);
    [req setValue:nsText(userAgent) forHTTPHeaderField:@"User-Agent"];
    if (method == "POST") {
        setBody(req, body);
        [req setValue:@"application/json" forHTTPHeaderField:@"Content-Type"];
    }
    Answer a;
    if (!sendRequest(req, limit + 2, 65536, a)) {
        HttpResult r;
        r.net = 3;
        r.detail = "timed out";
        return r;
    }
    return resultOf(a);
}

HttpResult httpCall(const std::string& method, const std::string& url, const std::string& body, const std::string& contentType,
                    const std::vector<std::string>& headers, const std::string& userAgent, int timeoutSec, size_t maxReply) {
    if (dect2::incognito::active() || !dect2::netgate::urlAllowed(url)) return incognitoResult();
    if (url.rfind("https://", 0) != 0) {
        HttpResult r;
        r.net = 4;
        r.detail = "only https:// addresses are used";
        return r;
    }
    const int limit = std::max(1, timeoutSec);
    NSMutableURLRequest* req = makeRequest(url, limit);
    if (!req) return badUrl();
    req.HTTPMethod = nsText(method);
    [req setValue:nsText(userAgent) forHTTPHeaderField:@"User-Agent"];
    if (!body.empty() || method == "POST" || method == "PUT") {
        setBody(req, body);
        [req setValue:contentType.empty() ? @"application/json" : nsText(contentType) forHTTPHeaderField:@"Content-Type"];
    }
    addHeaders(req, headers, true);
    Answer a;
    if (!sendRequest(req, limit + 2, maxReply + 1, a)) {
        HttpResult r;
        r.net = 3;
        r.detail = "timed out";
        return r;
    }
    return resultOf(a);
}

// ---- dialogs ----

std::string openFileDialog() {
    if (!envText("DECT2_NO_EXTERNAL").empty()) return {};
    DialogScope scope;
    @autoreleasepool {
        NSOpenPanel* panel = [NSOpenPanel openPanel];
        panel.canChooseFiles = YES;
        panel.canChooseDirectories = NO;
        panel.allowsMultipleSelection = NO;
        if ([panel runModal] != NSModalResponseOK) return {};
        return utf8Of(panel.URL.path);
    }
}

std::string openFolderDialog() {
    if (!envText("DECT2_NO_EXTERNAL").empty()) return {};
    DialogScope scope;
    @autoreleasepool {
        NSOpenPanel* panel = [NSOpenPanel openPanel];
        panel.canChooseFiles = NO;
        panel.canChooseDirectories = YES;
        panel.canCreateDirectories = YES;
        panel.allowsMultipleSelection = NO;
        if ([panel runModal] != NSModalResponseOK) return {};
        return utf8Of(panel.URL.path);
    }
}

std::string saveFileDialog(const char* defaultName) {
    if (!envText("DECT2_NO_EXTERNAL").empty()) return {};
    DialogScope scope;
    if (!dect2::incognito::maySave()) return {};
    @autoreleasepool {
        NSSavePanel* panel = [NSSavePanel savePanel];
        panel.nameFieldStringValue = nsText(defaultName ? defaultName : "");
        if ([panel runModal] != NSModalResponseOK) return {};
        return utf8Of(panel.URL.path);
    }
}

// ---- settings ----

Prefs& basePrefs() {
    static DefaultsPrefs store;
    return store;
}

// ---- fatal error ----

void showFatalError(const char* title, const char* text) {
    DialogScope scope;
    std::fprintf(stderr, "%s: %s\n", title, text);
    @autoreleasepool {
        [NSApplication sharedApplication];   // this can run before main()
        [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
        if (@available(macOS 14.0, *)) [NSApp activate];
        else {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
            [NSApp activateIgnoringOtherApps:YES];
#pragma clang diagnostic pop
        }
        NSAlert* alert = [[NSAlert alloc] init];
        alert.alertStyle = NSAlertStyleCritical;
        alert.messageText = nsText(title ? title : "");
        alert.informativeText = nsText(text ? text : "");
        [alert runModal];
    }
}

// ---- fonts, language, debugger ----

std::vector<std::string> uiFontCandidates() { return {"/System/Library/Fonts/Helvetica.ttc"}; }

std::vector<std::string> monoFontCandidates() { return {"/System/Library/Fonts/Menlo.ttc"}; }

std::vector<std::string> cjkFontCandidates(const std::string& lang) {
    const std::vector<std::string> ja = {"/System/Library/Fonts/ヒラギノ角ゴシック W3.ttc"};
    // Hiragino Sans GB first: one weight for every character, where STHeiti draws simplified radicals heavier.
    const std::vector<std::string> zh = {"/System/Library/Fonts/Hiragino Sans GB.ttc", "/System/Library/Fonts/PingFang.ttc",
                                         "/System/Library/Fonts/STHeiti Medium.ttc"};
    const std::vector<std::string> ko = {"/System/Library/Fonts/AppleSDGothicNeo.ttc", "/Library/Fonts/AppleGothic.ttf",
                                         "/System/Library/Fonts/Supplemental/AppleGothic.ttf"};
    return cjkFontOrder(lang, ja, zh, ko);
}

std::string uiLanguage() {
    NSString* first = [[NSLocale preferredLanguages] firstObject];
    return first ? utf8Of(first) : std::string("en");
}

bool debuggerAttached() {
    int mib[4] = {CTL_KERN, KERN_PROC, KERN_PROC_PID, (int)getpid()};
    struct kinfo_proc info;
    std::memset(&info, 0, sizeof info);
    size_t size = sizeof info;
    if (sysctl(mib, 4, &info, &size, nullptr, 0) != 0) return false;
    return (info.kp_proc.p_flag & P_TRACED) != 0;
}

}  // namespace plat
