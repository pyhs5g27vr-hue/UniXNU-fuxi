#!/usr/bin/env python3
"""Build NativeAdrenoMetal (Turnip Darwin + metal2vulkan) GPU addon and owner trust bundle for fuxi iOS 27.

Reuses UniXNU/scripts/build-boot-runtime.py's exact plugin build, addon packaging, and codesign
CDHash verification without requiring a decrypted OS DMG mount.
"""
import argparse
import importlib.util
import json
import os
import subprocess
import sys
import struct
import tempfile
import zlib
from pathlib import Path


def adapt_fuxi_plugin(source):
    # Include <mach-o/loader.h> for QuartzCore __TEXT,__text scanning in backboardd.
    dlfcn_inc = '#include <dlfcn.h>'
    if source.count(dlfcn_inc) != 1:
        raise SystemExit('Cannot locate <dlfcn.h> include in NativeAdrenoMetalPlugin.mm')
    source = source.replace(dlfcn_inc, dlfcn_inc + '\n#include <mach-o/loader.h>', 1)

    # Dynamic V57AP (iOS 27) fb-bgra=1 helper: locate IOMFBDisplay::framebuffer_pixel_format's
    # CADeviceIsVirtualized branch inside QuartzCore's __TEXT,__text without hardcoding J820AP
    # addresses, and fail closed unless exactly one candidate matches.
    patch_fn_anchor = '[[maybe_unused]] static unsigned patchFramebufferBranch(uintptr_t site) {'
    if source.count(patch_fn_anchor) != 1:
        raise SystemExit('Cannot locate patchFramebufferBranch in NativeAdrenoMetalPlugin.mm')
    fuxi_bgra_helper = r'''[[maybe_unused]] static bool fuxiHasFourCC(const uint32_t *insns, size_t lo, size_t hi, uint32_t fourcc) {
    const uint32_t lo16 = fourcc & 0xffffu, hi16 = (fourcc >> 16) & 0xffffu;
    const uint32_t movzLo = 0x52800000u | (lo16 << 5), movkHi = 0x72a00000u | (hi16 << 5);
    const uint32_t movzHi = 0x52a00000u | (hi16 << 5), movkLo = 0x72800000u | (lo16 << 5);
    for (size_t i = lo; i + 1 < hi; ++i) {
        const uint32_t a = insns[i], b = insns[i + 1];
        const uint32_t rd = a & 31u;
        if ((a & 0xffffffe0u) == movzLo && (b & 0xffffffe0u) == movkHi && (b & 31u) == rd) return true;
        if ((a & 0xffffffe0u) == movzHi && (b & 0xffffffe0u) == movkLo && (b & 31u) == rd) return true;
        // Also allow 1 intervening instruction between movz and movk.
        if (i + 2 < hi) {
            const uint32_t c = insns[i + 2];
            if ((a & 0xffffffe0u) == movzLo && (c & 0xffffffe0u) == movkHi && (c & 31u) == rd) return true;
            if ((a & 0xffffffe0u) == movzHi && (c & 0xffffffe0u) == movkLo && (c & 31u) == rd) return true;
        }
    }
    return false;
}
[[maybe_unused]] static unsigned patchFuxiFramebufferBranch(Gpu &gpu, void *caStartSym) {
    if (!caStartSym) return 0x6E40;
#if __has_feature(ptrauth_calls)
    void *rawSym = ptrauth_strip(caStartSym, ptrauth_key_function_pointer);
#else
    void *rawSym = caStartSym;
#endif
    Dl_info dli = {};
    if (!dladdr(rawSym, &dli) || !dli.dli_fbase) return 0x6E40;
    const auto *mh = reinterpret_cast<const struct mach_header_64 *>(dli.dli_fbase);
    if (mh->magic != MH_MAGIC_64) return 0x6E40;
    const uint8_t *cmdPtr = reinterpret_cast<const uint8_t *>(mh + 1);
    intptr_t slide = 0;
    uintptr_t textStart = 0;
    size_t textSize = 0;
    for (uint32_t c = 0; c < mh->ncmds; ++c) {
        const auto *lc = reinterpret_cast<const struct load_command *>(cmdPtr);
        if (lc->cmd == LC_SEGMENT_64) {
            const auto *seg = reinterpret_cast<const struct segment_command_64 *>(lc);
            if (!strncmp(seg->segname, "__TEXT", 16)) {
                slide = reinterpret_cast<intptr_t>(mh) - static_cast<intptr_t>(seg->vmaddr);
                const auto *secs = reinterpret_cast<const struct section_64 *>(seg + 1);
                for (uint32_t s = 0; s < seg->nsects; ++s) {
                    if (!strncmp(secs[s].sectname, "__text", 16)) {
                        textStart = static_cast<uintptr_t>(static_cast<intptr_t>(secs[s].addr) + slide);
                        textSize = static_cast<size_t>(secs[s].size);
                        break;
                    }
                }
                break;
            }
        }
        cmdPtr += lc->cmdsize;
    }
    const uintptr_t symAddr = reinterpret_cast<uintptr_t>(rawSym);
    if (!textStart || textSize < 4096 || symAddr < textStart || symAddr >= textStart + textSize) return 0x6E40;
    const auto *insns = reinterpret_cast<const uint32_t *>(textStart);
    const size_t count = textSize / 4;
    uintptr_t foundSite = 0;
    uint32_t foundWord = 0;
    unsigned foundCount = 0;
    auto scan = [&](bool strict) {
        foundSite = 0; foundWord = 0; foundCount = 0;
        for (size_t i = 8; i + 8 < count; ++i) {
            const uint32_t w = insns[i];
            if (strict) {
                if (w != 0x37000608u) continue;
            } else {
                if ((w & 0xfff80000u) != 0x37000000u) continue;
                const uint32_t imm14 = (w >> 5) & 0x3fffu;
                if (imm14 == 0 || imm14 >= 0x100u) continue;
            }
            const uint32_t rt = w & 31u;
            bool hasLdrb = false;
            for (size_t back = 1; back <= 6 && !hasLdrb; ++back) {
                const uint32_t p = insns[i - back];
                // ldrb wRt, [xRn, #imm12]
                if ((p & 0xffc0001fu) == (0x39400000u | rt)) {
                    const uint32_t rn = (p >> 5) & 31u;
                    for (size_t b2 = back + 1; b2 <= back + 8 && b2 <= i; ++b2) {
                        const uint32_t q = insns[i - b2];
                        // adrp xRn, #page
                        if ((q & 0x9f00001fu) == (0x90000000u | rn)) { hasLdrb = true; break; }
                    }
                }
            }
            if (!hasLdrb) continue;
            const size_t lo = i > 256 ? i - 256 : 0;
            const size_t hi = (i + 256 < count) ? i + 256 : count;
            if (!fuxiHasFourCC(insns, lo, hi, 0x52476841u)) continue; // 'RGhA'
            if (!fuxiHasFourCC(insns, lo, hi, 0x42475241u) && !fuxiHasFourCC(insns, lo, hi, 0x26424741u)) continue; // 'BGRA' or '&BGA'
            foundSite = textStart + i * 4;
            foundWord = w;
            ++foundCount;
        }
    };
    scan(true);
    if (foundCount != 1) scan(false);
    if (foundCount != 1) {
        os_log_error(OS_LOG_DEFAULT, "fuxi fb-bgra scan: matches=%u (expected 1)", foundCount);
        return 0x6E41;
    }
    const uint64_t unslid = static_cast<uint64_t>(static_cast<intptr_t>(foundSite) - slide);
    if (foundWord == 0xd503201fu) return 0x6E42;
    const vm_address_t page = foundSite & ~(uintptr_t)(vm_page_size - 1);
    if (vm_protect(mach_task_self(), page, vm_page_size, FALSE, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY) != KERN_SUCCESS) return 0x6E51;
    const uint32_t nop = 0xd503201fu;
    const bool wrote = vm_write(mach_task_self(), foundSite, (vm_offset_t)&nop, sizeof nop) == KERN_SUCCESS;
    const bool restored = vm_protect(mach_task_self(), page, vm_page_size, FALSE, VM_PROT_READ | VM_PROT_EXECUTE) == KERN_SUCCESS;
    sys_icache_invalidate((void *)foundSite, sizeof nop);
    os_log_error(OS_LOG_DEFAULT, "fuxi fb-bgra patched unslid=0x%llx word=0x%08x wrote=%d rest=%d",
                 (unsigned long long)unslid, foundWord, wrote ? 1 : 0, restored ? 1 : 0);
    if (!wrote) return 0x6E52;
    if (!restored) return 0x6E53;
    char msg[64];
    snprintf(msg, sizeof msg, "BGRA %llx %08x", (unsigned long long)unslid, foundWord);
    streamText(gpu, msg);
    return 0x6E42;
}
'''
    source = source.replace(patch_fn_anchor, fuxi_bgra_helper + patch_fn_anchor, 1)

    # Match the service published by GpuPowerProbe, including when other
    # IOAcceleratorES providers are present in the iOS registry.
    service_selection = '        setenv("TU_DARWIN_SERVICE", "AGXAccelerator", 1);'
    if source.count(service_selection) != 1:
        raise SystemExit('Cannot locate the AdrenoMetal Turnip service selection')
    entry = '        if (!nativeIsRenderServer()) return device = clientDevice(port);'
    if source.count(entry) != 1:
        raise SystemExit('Cannot locate the AdrenoMetal render-server initialization')
    source = source.replace(entry, service_selection + '\n' + entry, 1)

    # Capture the error from the actual attempt. A skipped directory or an
    # Objective-C exception does not set the bridge's thread-local error.
    order = '        static const unsigned order[] = {6, 5, 4, 0, 1, 2, 3};'
    attempt = '                device = native_bridge_metal_open(turnip, candidates[i], registryID, nullptr);'
    caught = '            } @catch (NSException *exception) {\n                device = nil;'
    for anchor, addition in (
        (order, '\n        std::string publishError = "no writable cache directory";'),
        (attempt, '\n                if (!device) publishError = nmb_last_error();'),
        (caught, '\n                publishError = exception.name.UTF8String ?: "Objective-C exception";'),
    ):
        if source.count(anchor) != 1:
            raise SystemExit('Cannot locate the AdrenoMetal render-server cache attempt')
        source = source.replace(anchor, anchor + addition, 1)

    old_report = (
        '            char text[64];\n'
        '            snprintf(text, sizeof text, "PUB no device: %.40s", nmb_last_error());\n'
        '            streamText(*gpu, text);'
    )
    # The marker stream fits 63 characters, including the PID and phase.
    new_report = r'''            const char *reason = publishError.c_str();
            const int pid = getpid();
            os_log_error(OS_LOG_DEFAULT, "NativeAdrenoMetal publish pid=%d: %{public}s", pid, reason);
            constexpr char prefix[] = "no bundled Vulkan device meets the runtime contract: ";
            if (!strncmp(reason, prefix, sizeof(prefix) - 1)) reason += sizeof(prefix) - 1;
            constexpr char enumerate[] = "vkEnumeratePhysicalDevices";
            const char *call = strstr(reason, enumerate);
            if (call) {
                reason = call + sizeof(enumerate) - 1;
                reason += strspn(reason, "\" ,:");
            }
            if (!*reason) reason = "no further detail";
            const char *phase = call ? "ENUM " : "";
            char text[64];
            if (snprintf(text, sizeof text, "PUB %d %s%s", pid, phase, reason) >= int(sizeof text))
                snprintf(text, sizeof text, "PUB %d %s%.8s..%.33s", pid, phase, reason, reason + strlen(reason) - 33);
            streamText(*gpu, text);'''
    if source.count(old_report) != 1:
        raise SystemExit('Cannot locate the AdrenoMetal device-open failure report')
    source = source.replace(old_report, new_report, 1)
    # fuxi panel brightness: ADT sets vmm-present, so CoreBrightness in backboardd picks VMBLControl (mode 3)
    # which drops every brightness request. Swizzle initBLControl: to physical mode 1, disable V57AP AOD state,
    # and forward BrightnessSystemInternal / BLControl slider & power updates to AppleARMBacklight.
    source += r"""
#include <objc/runtime.h>
#include <dlfcn.h>
static BOOL (*fuxiOriginalInitBLControl)(id, SEL, long long);
static BOOL fuxiInitBLControl(id self, SEL command, long long mode) {
    return fuxiOriginalInitBLControl(self, command, mode == 3 ? 1 : mode);
}
static unsigned fuxiBlService;
static int (*fuxiSetCFProp)(unsigned, void *, void *);
static void fuxiEnsureBacklightService(void) {
    if (fuxiBlService && fuxiSetCFProp) return;
    static void *iokit = NULL;
    if (!iokit) iokit = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW | RTLD_LOCAL);
    if (!iokit) return;
    if (!fuxiSetCFProp) fuxiSetCFProp = (int (*)(unsigned, void *, void *))dlsym(iokit, "IORegistryEntrySetCFProperty");
    void *(*matching)(const char *) = (void *(*)(const char *))dlsym(iokit, "IOServiceMatching");
    unsigned (*getService)(unsigned, void *) = (unsigned (*)(unsigned, void *))dlsym(iokit, "IOServiceGetMatchingService");
    if (!fuxiSetCFProp || !matching || !getService) return;
    unsigned svc = getService(0, matching("AppleARMBacklight"));
    if (svc) fuxiBlService = svc;
}
static void fuxiSendBacklightU32(NSString *key, uint32_t value) {
    fuxiEnsureBacklightService();
    if (!fuxiBlService || !fuxiSetCFProp) return;
    NSNumber *num = [NSNumber numberWithUnsignedInt:value];
    fuxiSetCFProp(fuxiBlService, (__bridge void *)key, (__bridge void *)num);
}
static void fuxiObserveBrightnessProp(id keyObj, id propObj) {
    if (![keyObj isKindOfClass:[NSString class]]) return;
    NSString *key = (NSString *)keyObj;
    if ([key isEqualToString:@"DisplayBrightness"] || [key isEqualToString:@"DisplayBrightness2"] ||
        [key isEqualToString:@"DisplayBrightnessTarget"]) {
        double level = -1.0;
        if ([propObj isKindOfClass:[NSNumber class]]) {
            level = [(NSNumber *)propObj doubleValue];
        } else if ([propObj isKindOfClass:[NSDictionary class]]) {
            NSDictionary *dict = (NSDictionary *)propObj;
            id b = dict[@"Brightness"] ?: dict[@"DisplayBrightness"];
            if ([b isKindOfClass:[NSNumber class]]) level = [(NSNumber *)b doubleValue];
        }
        if (level >= 0.0 && level <= 1.0) {
            uint32_t scaled = (uint32_t)(level * 65535.0 + 0.5);
            if (scaled > 65535u) scaled = 65535u;
            fuxiSendBacklightU32(@"fuxi-slider", scaled);
        }
    } else if ([key isEqualToString:@"DisplayBrightnessFactor"] || [key isEqualToString:@"DisplayBrightnessFactorWithFade"]) {
        double factor = -1.0;
        if ([propObj isKindOfClass:[NSNumber class]]) {
            factor = [(NSNumber *)propObj doubleValue];
        } else if ([propObj isKindOfClass:[NSDictionary class]]) {
            NSDictionary *dict = (NSDictionary *)propObj;
            id f = dict[@"DisplayBrightnessFactor"] ?: dict[@"Factor"];
            if ([f isKindOfClass:[NSNumber class]]) factor = [(NSNumber *)f doubleValue];
        }
        if (factor >= 0.0) fuxiSendBacklightU32(@"fuxi-display-power", factor > 0.001 ? 1u : 0u);
    } else if ([key isEqualToString:@"DisplayMode"] || [key isEqualToString:@"DisplayPower"] || [key isEqualToString:@"DisplayState"]) {
        if ([propObj isKindOfClass:[NSNumber class]]) {
            fuxiSendBacklightU32(@"fuxi-display-power", [(NSNumber *)propObj longLongValue] != 0 ? 1u : 0u);
        }
    }
}
static void fuxiDisableAodGetter(const char *cls, const char *name) {
    Class c = objc_getClass(cls);
    SEL sel = sel_registerName(name);
    Method m = c ? class_getInstanceMethod(c, sel) : NULL;
    if (!m || method_getNumberOfArguments(m) != 2) return;
    method_setImplementation(m, imp_implementationWithBlock(^BOOL(id self) { (void)self; return NO; }));
}
__attribute__((constructor)) static void fuxiBacklightMode(void) {
    if (strcmp(getprogname(), "backboardd")) return;
    @autoreleasepool {
        dlopen("/System/Library/PrivateFrameworks/CoreBrightness.framework/CoreBrightness", RTLD_NOW);
        Class bsi = objc_getClass("BrightnessSystemInternal");
        Method method = bsi ? class_getInstanceMethod(bsi, sel_registerName("initBLControl:")) : NULL;
        char type[16] = "";
        if (method) method_getArgumentType(method, 2, type, sizeof(type));
        if (method && method_getNumberOfArguments(method) == 3 && type[0] && strchr("qQlL", type[0])) {
            fuxiOriginalInitBLControl = (BOOL (*)(id, SEL, long long))method_setImplementation(method, (IMP)fuxiInitBLControl);
            NSLog(@"[fuxi backlight] physical brightness control selected");
        }
        if (bsi) {
            SEL s3 = sel_registerName("setProperty:forKey:client:");
            Method m3 = class_getInstanceMethod(bsi, s3);
            if (m3 && method_getNumberOfArguments(m3) == 5) {
                __block BOOL (*orig)(id, SEL, id, id, id) = (BOOL (*)(id, SEL, id, id, id))method_getImplementation(m3);
                method_setImplementation(m3, imp_implementationWithBlock(^BOOL(id self, id prop, id key, id client) {
                    fuxiObserveBrightnessProp(key, prop);
                    return orig(self, s3, prop, key, client);
                }));
            }
            SEL s2 = sel_registerName("setProperty:forKey:");
            Method m2 = class_getInstanceMethod(bsi, s2);
            if (m2 && method_getNumberOfArguments(m2) == 4) {
                __block BOOL (*orig)(id, SEL, id, id) = (BOOL (*)(id, SEL, id, id))method_getImplementation(m2);
                method_setImplementation(m2, imp_implementationWithBlock(^BOOL(id self, id prop, id key) {
                    fuxiObserveBrightnessProp(key, prop);
                    return orig(self, s2, prop, key);
                }));
            }
        }
        fuxiDisableAodGetter("CBAODState", "isAODSupported");
        fuxiDisableAodGetter("CBAODModule", "aodEnabled");
    }
}
"""
    return source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--unixnu', type=Path, required=True, help='Path to the UniXNU checkout')
    parser.add_argument('--apple-trust', type=Path, required=True, help='Original Apple trust cache bundle')
    parser.add_argument('--output-addon', type=Path, required=True, help='Output NGPUADD2 gpuaddon.bin path')
    parser.add_argument('--output-trust', type=Path, required=True, help='Output owner trust bundle path')
    parser.add_argument('--target', choices=('ios27', 'ios', 'macos27'), default='ios27')
    args = parser.parse_args()

    unixnu = args.unixnu.expanduser().resolve()
    apple_trust = args.apple_trust.expanduser().resolve()
    out_addon = args.output_addon.expanduser().resolve()
    out_trust = args.output_trust.expanduser().resolve()
    if not apple_trust.is_file():
        raise SystemExit(f'Apple trust bundle missing: {apple_trust}')

    # Load UniXNU's build-boot-runtime.py so build_plugin() and addon_hashes() stay identical.
    runtime_script = unixnu / 'scripts/build-boot-runtime.py'
    spec = importlib.util.spec_from_file_location('unixnu_build_boot_runtime', runtime_script)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    out_addon.parent.mkdir(parents=True, exist_ok=True)
    out_trust.parent.mkdir(parents=True, exist_ok=True)

    # Upstream AdrenoMetal@85832c3 has two iPadOS/macOS assumptions that need adaptation for fuxi V57AP:
    # 1. NativeBridgeMetalFrontend.mm:2606 uses MTLBarrierScopeRenderTargets (1<<2, API_UNAVAILABLE(ios));
    #    substitute the equivalent typed bitmask when compiling for iOS.
    # 2. NativeAdrenoMetalPlugin.mm:520-561 hardcodes J820AP (iPadOS 27) QuartzCore addresses relative to
    #    CARenderServerStart (0x1846dce88) and writes directly into __DATA_DIRTY; on V57AP (iPhone 17)
    #    those offsets miss and can corrupt/crash backboardd, while the preceding setenv() calls already
    #    configure CA_DISPLAY_EDR_HEADROOM / CA_FP16_MIN_HEADROOM / CA_ALLOW_EDR_MIRRORING safely.
    frontend = unixnu / 'drivers/AdrenoMetal/NativeBridgeMetalFrontend.mm'
    plugin_mm = unixnu / 'drivers/AdrenoMetal/NativeAdrenoMetalPlugin.mm'
    restores = []
    try:
        if args.target in ('ios', 'ios27'):
            if frontend.is_file():
                text = frontend.read_text()
                old = 'if(scope&~(MTLBarrierScopeBuffers|MTLBarrierScopeTextures|MTLBarrierScopeRenderTargets))'
                new = 'if(scope&~(MTLBarrierScopeBuffers|MTLBarrierScopeTextures|(MTLBarrierScope)(1UL<<2)))'
                if old in text:
                    restores.append((frontend, text))
                    frontend.write_text(text.replace(old, new, 1))
            if plugin_mm.is_file():
                text = plugin_mm.read_text()
                old_qc = (
                    '#if !TARGET_OS_OSX\n'
                    '        // The stored option values and the framebuffer branch are addresses of iPadOS 27\'s QuartzCore (24A446).'
                )
                new_qc = (
                    '#if !TARGET_OS_OSX\n'
                    '        if (!strcmp(getprogname(), "backboardd") && bootArgSet("fb-bgra=1")) {\n'
                    '            if (void *caStart = dlsym(RTLD_DEFAULT, "CARenderServerStart"))\n'
                    '                gpu->mark(patchFuxiFramebufferBranch(*gpu, caStart));\n'
                    '        }\n'
                    '#endif\n'
                    '#if 0 // Disabled J820AP hardcoded QuartzCore addresses on fuxi V57AP\n'
                    '        // The stored option values and the framebuffer branch are addresses of iPadOS 27\'s QuartzCore (24A446).'
                )
                adapted = adapt_fuxi_plugin(text.replace(old_qc, new_qc, 1))
                restores.append((plugin_mm, text))
                plugin_mm.write_text(adapted)

        plugin = mod.build_plugin(args.target)
    finally:
        for path, original in restores:
            path.write_text(original)
    with tempfile.TemporaryDirectory(prefix='fuxi-gpu-addon-', dir=out_addon.parent) as td:
        work = Path(td)
        candidate_addon = work / 'gpuaddon.bin'
        subprocess.run(
            [sys.executable, str(unixnu / 'scripts/make-gpu-addon.py'), '--publish', '--no-daemon', str(candidate_addon)],
            cwd=unixnu,
            env=dict(os.environ, ADRENO_PLUGIN_DIR=str(plugin)),
            check=True,
        )

        # Build ShengAudio.driver (arm64e-apple-ios27.0) and append audio/ShengAudio.driver/* into NGPUADD2
        # BEFORE addon_hashes() runs so its CDHash is automatically included in owner-trust.bundle.
        audio_hal_script = Path(__file__).resolve().parent / 'build-sheng-audio-hal.py'
        if audio_hal_script.is_file():
            audio_out = work / 'audio-hal'
            subprocess.run([sys.executable, str(audio_hal_script), str(audio_out), 'arm64e-apple-ios27.0'], check=True)
            driver_dir = audio_out / 'ShengAudio.driver'
            cur = bytearray(candidate_addon.read_bytes())
            if cur[:8] != b'NGPUADD2':
                raise SystemExit('Unexpected gpuaddon magic before appending ShengAudio.driver')
            cur_count, cur_res, cur_total = struct.unpack_from('<IIQ', cur, 8)
            if cur_total != len(cur):
                raise SystemExit(f'NGPUADD2 length mismatch: {cur_total} != {len(cur)}')
            added = 0
            for fp in sorted(driver_dir.rglob('*')):
                if not fp.is_file():
                    continue
                rel = 'audio/ShengAudio.driver/' + fp.relative_to(driver_dir).as_posix()
                raw = fp.read_bytes()
                packed = zlib.compress(raw, 6)
                mode = 0o755 if fp.name == 'ShengAudio' else 0o644
                name_b = rel.encode('utf-8') + b'\x00'
                rec = bytearray()
                rec.extend(struct.pack('<IIQQ', len(name_b), mode, len(raw), len(packed)))
                rec.extend(name_b)
                rec.extend(b'\x00' * ((-len(name_b)) & 7))
                rec.extend(packed)
                rec.extend(b'\x00' * ((-len(packed)) & 7))
                cur.extend(rec)
                added += 1
            struct.pack_into('<IIQ', cur, 8, cur_count + added, cur_res, len(cur))
            candidate_addon.write_bytes(cur)
            print(f'PASS: appended ShengAudio.driver ({added} files) into NGPUADD2 ({len(cur)} bytes)')

        hashes = mod.addon_hashes(candidate_addon, work / 'addon')
        if not hashes:
            raise SystemExit('No verified executable CDHashes extracted from GPU addon')
        candidate_trust = work / 'owner-trust.bundle'
        subprocess.run(
            [sys.executable, str(unixnu / 'scripts/trust-append-module.py'), str(apple_trust), str(candidate_trust), *hashes],
            cwd=unixnu,
            check=True,
        )
        candidate_addon.replace(out_addon)
        candidate_trust.replace(out_trust)

    report = {
        'target': args.target,
        'plugin_dir': str(plugin),
        'gpu_addon': str(out_addon),
        'gpu_addon_bytes': out_addon.stat().st_size,
        'owner_trust': str(out_trust),
        'cdhashes': hashes,
    }
    out_addon.with_suffix('.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'PASS: fuxi GPU addon ({out_addon.stat().st_size} bytes) + owner trust ({len(hashes)} CDHashes)')


if __name__ == '__main__':
    main()
