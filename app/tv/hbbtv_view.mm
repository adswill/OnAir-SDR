// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "hbbtv_view.h"
#include "hbbtv_logic.h"
#include "dect2/net/netgate.h"
#include "i18n/i18n.h"
#import <AppKit/AppKit.h>
#import <WebKit/WebKit.h>
#define GLFW_EXPOSE_NATIVE_COCOA
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>

extern GLFWwindow* gWindow;

// What a page expects of a TV set (ETSI TS 102 796, OIPF DAE), as far as a launcher and its pages need it: the application manager, the
// configuration, the broadcast video object (transparent: OnAir's picture is under it) and the key codes.
static NSString* const kPageApi = @R"JS(
(function () {
  if (window.__onair) return; window.__onair = true;
  ['RTCPeerConnection', 'webkitRTCPeerConnection'].forEach(function (n) { try { delete window[n]; } catch (e) {} });   // it would reach local addresses past the content rules
  var K = { VK_RED: 403, VK_GREEN: 404, VK_YELLOW: 405, VK_BLUE: 406, VK_LEFT: 37, VK_UP: 38, VK_RIGHT: 39, VK_DOWN: 40, VK_ENTER: 13, VK_BACK: 461,
            VK_PLAY: 415, VK_PAUSE: 19, VK_STOP: 413, VK_FAST_FWD: 417, VK_REWIND: 412, VK_PLAY_PAUSE: 463 };
  for (var d = 0; d < 10; d++) K['VK_' + d] = 48 + d;
  function KeyEv() {} for (var k in K) { if (!(k in window)) window[k] = K[k]; KeyEv[k] = K[k]; try { KeyboardEvent[k] = K[k]; } catch (e) {} }
  window.KeyEvent = window.KeyEvent || KeyEv;
  var mask = 0x3FF;
  var keyset = { RED: 1, GREEN: 2, YELLOW: 4, BLUE: 8, NAVIGATION: 16, VCR: 32, SCROLL: 64, INFO: 128, NUMERIC: 256, ALPHA: 512, OTHER: 1024, value: mask,
                 maximumValue: mask, setValue: function (v) { this.value = v; return v; }, getKeyIcon: function () { return null; } };
  var channel = { channelType: 0, name: window.__onairChannel || '', onid: 0, tsid: 0, sid: 0, ccid: 'ccid:1', idType: 12, majorChannel: 1 };
  var app = { visible: true, active: true, permissions: null, window: window,
    show: function () { document.documentElement.style.visibility = 'visible'; return true; }, hide: function () { document.documentElement.style.visibility = 'hidden'; return true; },
    activate: function () {}, deactivate: function () {}, activateInput: function () { return true; },
    createApplication: function (u) { if (/^https?:/i.test(new URL(u, location.href).href)) { location.href = u; return app; } return null; },
    destroyApplication: function () { window.webkit.messageHandlers.onair.postMessage('close'); },
    privateData: { keyset: keyset, currentChannel: channel, getFreeMem: function () { return 64 << 20; } }, addEventListener: function () {}, removeEventListener: function () {} };
  app.privateData.window = window;
  function put(o, p) { for (var k in p) { try { Object.defineProperty(o, k, { value: p[k], writable: true, configurable: true }); } catch (e) {} } }
  function dress(o) {
    if (!o || o.__tv || !o.getAttribute) return; var t = (o.type || o.getAttribute('type') || '').toLowerCase(); if (!t) return;
    if (t === 'application/oipfapplicationmanager') { o.__tv = 1; put(o, { getOwnerApplication: function () { return app; }, onLowMemory: null }); }
    else if (t === 'application/oipfconfiguration') { o.__tv = 1; put(o, { configuration: { preferredAudioLanguage: 'eng', preferredSubtitleLanguage: 'eng', preferredUILanguage: 'eng', countryId: '', subtitlesEnabled: false },
        localSystem: { deviceID: '', modelName: 'SDR', vendorName: 'OnAir', softwareVersion: '1', hardwareVersion: '1' } }); }
    else if (t === 'application/oipfcapabilities') { o.__tv = 1; put(o, { xmlCapabilities: new DOMParser().parseFromString('<profilelist><ui_profile name="OITF_HD_UIPROF+TRICKMODE"/></profilelist>', 'text/xml'), extraSDVideoDecodes: 0, extraHDVideoDecodes: 0, hasCapability: function () { return true; } }); }
    else if (t === 'video/broadcast') { o.__tv = 1; o.style.background = 'transparent';
      put(o, { playState: 2, currentChannel: channel, programmes: [], bindToCurrentChannel: function () { var s = this; setTimeout(function () { if (s.onPlayStateChange) s.onPlayStateChange(2); s.dispatchEvent(new Event('PlayStateChange')); }, 0); return channel; },
        setChannel: function () {}, release: function () { this.playState = 0; }, stop: function () { this.playState = 3; }, setFullScreen: function () {}, getChannelConfig: function () { return { channelList: { length: 1, item: function () { return channel; }, 0: channel }, favouriteLists: [] }; },
        createChannelObject: function () { return channel; }, addStreamEventListener: function () {}, removeStreamEventListener: function () {}, setVolume: function () { return true; }, getVolume: function () { return 100; }, getComponents: function () { return []; } }); }
  }
  function all(n) { if (!n) return; if (n.tagName && n.tagName.toLowerCase() === 'object') dress(n); if (n.getElementsByTagName) { var l = n.getElementsByTagName('object'); for (var i = 0; i < l.length; i++) dress(l[i]); } }
  var by = Document.prototype.getElementById; Document.prototype.getElementById = function (i) { var e = by.call(this, i); dress(e); return e; };
  var sa = Element.prototype.setAttribute; Element.prototype.setAttribute = function (a, v) { sa.call(this, a, v); if (String(a).toLowerCase() === 'type') dress(this); };
  new MutationObserver(function (m) { m.forEach(function (x) { x.addedNodes.forEach(all); }); }).observe(document, { childList: true, subtree: true });
  window.oipfObjectFactory = { isObjectSupported: function (t) { return /oipf|broadcast/i.test(t); }, createVideoBroadcastObject: function () { var o = document.createElement('object'); o.setAttribute('type', 'video/broadcast'); return o; },
    createApplicationManagerObject: function () { var o = document.createElement('object'); o.setAttribute('type', 'application/oipfApplicationManager'); return o; }, createConfigurationObject: function () { var o = document.createElement('object'); o.setAttribute('type', 'application/oipfConfiguration'); return o; } };
  window.__onairKey = function (c) {
    var t = document.activeElement || document.body || document;
    ['keydown', 'keypress', 'keyup'].forEach(function (n) { var e = new KeyboardEvent(n, { bubbles: true, cancelable: true }); ['keyCode', 'which', 'charCode'].forEach(function (p) { Object.defineProperty(e, p, { get: function () { return c; } }); });
      var go = t.dispatchEvent(e); if (n === 'keydown' && go && c === 13 && t.click && t !== document.body) t.click(); });
  };
  var css = document.createElement('style'); css.textContent = 'html,body{background-color:transparent}'; (document.head || document.documentElement).prepend(css);
})();
)JS";

static constexpr int64_t kMaxPage = 16 << 20;
static NSString* text(const char* s) { return [NSString stringWithUTF8String:s] ?: @""; }
static bool allowed(NSURL* u) { return u.absoluteString && hbbtv::publicWebAddress(u.absoluteString.UTF8String); }

// Only a picture: the mouse, the keyboard, shortcuts and dropped files stay with OnAir's own window
@interface OnAirTvView : WKWebView
@end
@implementation OnAirTvView
- (NSView*)hitTest:(NSPoint)p { return nil; }
- (BOOL)acceptsFirstResponder { return NO; }
- (BOOL)becomeFirstResponder { return NO; }
- (BOOL)canBecomeKeyView { return NO; }
- (BOOL)performKeyEquivalent:(NSEvent*)e { return NO; }
- (void)addTrackingArea:(NSTrackingArea*)a {}   // no hover events, no cursor changes
- (void)registerForDraggedTypes:(NSArray<NSPasteboardType>*)t {}
@end

@interface OnAirTvPage : NSObject <WKNavigationDelegate, WKUIDelegate, WKDownloadDelegate, WKScriptMessageHandler>
@property(nonatomic, strong) WKWebView* view;
@property(nonatomic, copy) NSString* note;
@property(nonatomic) BOOL wantClose;
@property(nonatomic, strong) WKDownload* download;   // the page itself, when its type is one WebKit does not show
@property(nonatomic, strong) NSURL* file;
@property(nonatomic, strong) NSURL* from;
@property(nonatomic, copy) NSString* encoding;
@property(nonatomic, strong) NSData* asXml;          // shown as XHTML and not yet known to be well formed
@end

@implementation OnAirTvPage
- (void)userContentController:(WKUserContentController*)c didReceiveScriptMessage:(WKScriptMessage*)m { if ([m.body isEqual:@"close"]) self.wantClose = YES; }

// ---- where it may go (also asked for every redirect)
- (void)webView:(WKWebView*)v decidePolicyForNavigationAction:(WKNavigationAction*)a decisionHandler:(void (^)(WKNavigationActionPolicy))done {
    NSURL* u = a.request.URL;
    const bool inner = a.targetFrame && !a.targetFrame.mainFrame;
    const bool blank = [u.absoluteString isEqualToString:@"about:blank"] || (inner && [u.absoluteString isEqualToString:@"about:srcdoc"]);
    const bool ok = a.targetFrame && !a.shouldPerformDownload && (blank || allowed(u));
    if (!ok && !inner && a.targetFrame) self.note = text(tr("The channel's app led to an address that is not allowed."));
    done(ok ? WKNavigationActionPolicyAllow : WKNavigationActionPolicyCancel);
}
// HbbTV pages come as application/vnd.hbbtv.xhtml+xml, which WebKit does not show: the answer goes to a file, and from there into the view
- (void)webView:(WKWebView*)v decidePolicyForNavigationResponse:(WKNavigationResponse*)r decisionHandler:(void (^)(WKNavigationResponsePolicy))done {
    if (r.canShowMIMEType) { done(WKNavigationResponsePolicyAllow); return; }
    if (!r.forMainFrame) { done(WKNavigationResponsePolicyCancel); return; }
    NSString* mime = r.response.MIMEType.lowercaseString;
    const bool page = [mime containsString:@"hbbtv"] || [mime containsString:@"ce-html"] || [mime containsString:@"xhtml"];
    if (!page || !allowed(r.response.URL) || r.response.expectedContentLength > kMaxPage) {
        self.note = text(tr("The channel's app is of a kind that cannot be shown."));
        done(WKNavigationResponsePolicyCancel);
        return;
    }
    [self dropDownload];
    self.from = r.response.URL;
    self.encoding = r.response.textEncodingName;
    done(WKNavigationResponsePolicyDownload);
}

// ---- the page as a file
- (void)webView:(WKWebView*)v navigationAction:(WKNavigationAction*)a didBecomeDownload:(WKDownload*)d { [d cancel:nil]; }
- (void)webView:(WKWebView*)v navigationResponse:(WKNavigationResponse*)r didBecomeDownload:(WKDownload*)d {
    if (!self.view) { [d cancel:nil]; return; }
    self.download = d;
    d.delegate = self;
    [d.progress addObserver:self forKeyPath:@"completedUnitCount" options:0 context:nullptr];
}
- (void)observeValueForKeyPath:(NSString*)k ofObject:(id)o change:(NSDictionary*)c context:(void*)x {
    NSProgress* p = o;
    if (p.completedUnitCount <= kMaxPage) return;
    dispatch_async(dispatch_get_main_queue(), ^{
        if (self.download.progress != p) return;
        [self dropDownload];
        self.note = text(tr("The channel's app did not load."));
    });
}
- (void)download:(WKDownload*)d decideDestinationUsingResponse:(NSURLResponse*)r suggestedFilename:(NSString*)n completionHandler:(void (^)(NSURL*))done {
    if (d != self.download) { done(nil); return; }
    self.file = [NSURL fileURLWithPath:[NSTemporaryDirectory() stringByAppendingPathComponent:[@"onair-tv-" stringByAppendingString:NSUUID.UUID.UUIDString]]];
    done(self.file);
}
- (void)download:(WKDownload*)d willPerformHTTPRedirection:(NSHTTPURLResponse*)r newRequest:(NSURLRequest*)q decisionHandler:(void (^)(WKDownloadRedirectPolicy))done {
    done(allowed(q.URL) ? WKDownloadRedirectPolicyAllow : WKDownloadRedirectPolicyCancel);
}
- (void)download:(WKDownload*)d didFailWithError:(NSError*)e resumeData:(NSData*)x {
    if (d != self.download) return;
    [self dropDownload];
    self.note = e.localizedDescription;
}
- (void)downloadDidFinish:(WKDownload*)d {
    if (d != self.download) return;
    NSNumber* size = nil;
    [self.file getResourceValue:&size forKey:NSURLFileSizeKey error:nil];
    NSData* page = size && size.longLongValue <= kMaxPage ? [NSData dataWithContentsOfURL:self.file] : nil;
    [self dropDownload];
    if (!page.length) { self.note = text(tr("The channel's app did not load.")); return; }
    self.asXml = page;
    [self.view loadData:page MIMEType:@"application/xhtml+xml" characterEncodingName:self.encoding ?: @"utf-8" baseURL:self.from];
}
- (void)dropDownload {
    WKDownload* d = self.download;
    self.download = nil;
    if (d) { [d.progress removeObserver:self forKeyPath:@"completedUnitCount"]; [d cancel:nil]; }
    if (self.file) [NSFileManager.defaultManager removeItemAtURL:self.file error:nil];
    self.file = nil;
}

// ---- how it went
- (void)webView:(WKWebView*)v didFailProvisionalNavigation:(WKNavigation*)n withError:(NSError*)e { if (e.code != 102 && e.code != NSURLErrorCancelled) self.note = e.localizedDescription; }   // 102: cancelled or made a file above
- (void)webView:(WKWebView*)v didFinishNavigation:(WKNavigation*)n {
    self.note = nil;
    NSData* page = self.asXml;
    if (!page) return;
    __weak OnAirTvPage* me = self;
    [v evaluateJavaScript:@"document.getElementsByTagName('parsererror').length" inFrame:nil inContentWorld:WKContentWorld.defaultClientWorld completionHandler:^(id got, NSError* e) {
        OnAirTvPage* s = me;
        if (!s.view || s.asXml != page) return;
        s.asXml = nil;
        if ([got isKindOfClass:NSNumber.class] && [got intValue] > 0) [s.view loadData:page MIMEType:@"text/html" characterEncodingName:s.encoding ?: @"utf-8" baseURL:s.from];   // not well formed: read it as HTML
    }];
}
- (void)webViewWebContentProcessDidTerminate:(WKWebView*)v { self.note = text(tr("The channel's app stopped.")); }

// ---- what a page may not do
- (void)webView:(WKWebView*)v requestMediaCapturePermissionForOrigin:(WKSecurityOrigin*)o initiatedByFrame:(WKFrameInfo*)f type:(WKMediaCaptureType)t decisionHandler:(void (^)(WKPermissionDecision))done { done(WKPermissionDecisionDeny); }
- (WKWebView*)webView:(WKWebView*)v createWebViewWithConfiguration:(WKWebViewConfiguration*)c forNavigationAction:(WKNavigationAction*)a windowFeatures:(WKWindowFeatures*)w { return nil; }
- (void)webView:(WKWebView*)v runJavaScriptAlertPanelWithMessage:(NSString*)m initiatedByFrame:(WKFrameInfo*)f completionHandler:(void (^)(void))done { done(); }
- (void)webView:(WKWebView*)v runJavaScriptConfirmPanelWithMessage:(NSString*)m initiatedByFrame:(WKFrameInfo*)f completionHandler:(void (^)(BOOL))done { done(NO); }
- (void)webView:(WKWebView*)v runJavaScriptTextInputPanelWithPrompt:(NSString*)p defaultText:(NSString*)t initiatedByFrame:(WKFrameInfo*)f completionHandler:(void (^)(NSString*))done { done(nil); }
- (void)webView:(WKWebView*)v runOpenPanelWithParameters:(WKOpenPanelParameters*)p initiatedByFrame:(WKFrameInfo*)f completionHandler:(void (^)(NSArray<NSURL*>*))done { done(nil); }
@end

namespace hbbtv {
namespace {
OnAirTvPage* gPage = nil;
NSString* gRefused = nil;   // why the last open() showed nothing
bool gPlaced = false;
}

bool available() { return true; }
bool isOpen() { return gPage != nil; }
std::string status() {
    NSString* n = gPage ? gPage.note : gRefused;
    return n ? std::string(n.UTF8String) : std::string();
}

void open(const std::string& url, const std::string& channel) {
    close();
    gRefused = nil;
    NSURL* u = [NSURL URLWithString:text(url.c_str())];
    if (!u || !publicWebAddress(url) || !allowed(u)) { gRefused = text(tr("The channel's app led to an address that is not allowed.")); return; }
    if (!dect2::netgate::programAllowed()) { gRefused = text(tr("Opening other programs and web links is off in incognito.")); return; }   // WebKit connects past the gate
    if (!gWindow) return;
    WKWebViewConfiguration* c = [WKWebViewConfiguration new];
    c.websiteDataStore = WKWebsiteDataStore.nonPersistentDataStore;
    c.mediaTypesRequiringUserActionForPlayback = WKAudiovisualMediaTypeNone;
    c.allowsAirPlayForMediaPlayback = NO;
    c.preferences.javaScriptCanOpenWindowsAutomatically = NO;
    NSData* nm = [NSJSONSerialization dataWithJSONObject:@[ text(channel.c_str()) ] options:0 error:nil];
    NSString* js = [NSString stringWithFormat:@"window.__onairChannel=%@[0];\n%@", [[NSString alloc] initWithData:nm encoding:NSUTF8StringEncoding], kPageApi];
    [c.userContentController addUserScript:[[WKUserScript alloc] initWithSource:js injectionTime:WKUserScriptInjectionTimeAtDocumentStart forMainFrameOnly:NO]];
    OnAirTvPage* page = gPage = [OnAirTvPage new];
    [c.userContentController addScriptMessageHandler:page name:@"onair"];
    WKWebView* v = [[OnAirTvView alloc] initWithFrame:NSMakeRect(0, 0, 1280, 720) configuration:c];
    v.customUserAgent = @"Mozilla/5.0 AppleWebKit/605.1.15 (KHTML, like Gecko) HbbTV/1.5.1 (;OnAir;SDR;1;1;)";
    v.navigationDelegate = page;
    v.UIDelegate = page;
    [v setValue:@NO forKey:@"drawsBackground"];   // the picture is under the page
    v.hidden = YES;
    page.view = v;
    [((NSWindow*)glfwGetCocoaWindow(gWindow)).contentView addSubview:v];
    // nothing is loaded before the rules that keep the page off the local network are in place
    [WKContentRuleListStore.defaultStore compileContentRuleListForIdentifier:@"onair-tv-local" encodedContentRuleList:text(contentRules().c_str()) completionHandler:^(WKContentRuleList* rules, NSError* e) {
        if (gPage != page) return;
        if (!rules) { page.note = text(tr("The channel's app did not load.")); NSLog(@"HbbTV content rules: %@", e); return; }
        [page.view.configuration.userContentController addContentRuleList:rules];
        [page.view loadRequest:[NSURLRequest requestWithURL:u cachePolicy:NSURLRequestUseProtocolCachePolicy timeoutInterval:20]];
    }];
}

void place(float x, float y, float w, float h) {
    if (!gPage) return;
    gPlaced = true;
    WKWebView* v = gPage.view;
    NSView* in = v.superview;
    const NSRect r = NSMakeRect(x, in.flipped ? y : in.bounds.size.height - y - h, w, h);
    if (!NSEqualRects(v.frame, r)) { v.frame = r; v.pageZoom = w / 1280.0; }   // the pages are made for 1280 x 720
    v.hidden = NO;
}

void endFrame() {
    if (!gPage) return;
    if (gPage.wantClose || dect2::netgate::active()) { close(); return; }
    if (!gPlaced) gPage.view.hidden = YES;
    gPlaced = false;
}

void key(Key k, int digit) {
    if (!gPage) return;
    static const int code[] = {403, 404, 405, 406, 38, 40, 37, 39, 13, 461, 48};
    const int c = code[(int)k] + (k == Key::Digit0 ? digit : 0);
    [gPage.view evaluateJavaScript:[NSString stringWithFormat:@"window.__onairKey&&__onairKey(%d)", c] completionHandler:nil];
}

void close() {
    if (!gPage) return;
    [gPage dropDownload];
    [gPage.view stopLoading];
    [gPage.view.configuration.userContentController removeScriptMessageHandlerForName:@"onair"];
    [gPage.view removeFromSuperview];
    gPage.view = nil;
    gPage = nil;
}

Viewer& systemViewer() {
    struct V : Viewer {
        void open(const std::string& url, const std::string& channel) override { hbbtv::open(url, channel); }
        bool isOpen() const override { return hbbtv::isOpen(); }
        void close() override { hbbtv::close(); }
    };
    static V v;
    return v;
}
}  // namespace hbbtv
