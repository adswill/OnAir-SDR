// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Screen reader support (#667): the NSWindow behind the GLFW window, for AccessKit's macOS adapter (a11y_tree.cpp).
#ifdef ONAIR_ACCESSKIT
#define GLFW_EXPOSE_NATIVE_COCOA
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#import <Cocoa/Cocoa.h>
#include <objc/runtime.h>

void* a11yCocoaWindow(GLFWwindow* w) { return w ? (__bridge void*)glfwGetCocoaWindow(w) : nullptr; }

// #809: on Macs with a Touch Bar, AppKit observes the window's content view through key-value observing, which swaps the
// view's class at run time. AccessKit's subclassing adapter cannot subclass an observed view and aborts the process, so
// the caller skips the adapter (no screen reader tree) instead. An observed object's runtime class differs from -class.
bool a11yCocoaViewObserved(GLFWwindow* w) {
    NSWindow* win = w ? glfwGetCocoaWindow(w) : nil;
    NSView* v = win ? [win contentView] : nil;
    return v && object_getClass(v) != [v class];
}
#endif
