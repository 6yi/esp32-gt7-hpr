package main

/*
#cgo darwin CFLAGS: -x objective-c
#cgo darwin LDFLAGS: -framework Foundation -framework CoreFoundation -framework IOKit

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/hid/IOHIDManager.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

typedef struct {
	uintptr_t device;
	int vendor_id;
	int product_id;
	int usage_page;
	int usage;
	int location_id;
	char* product;
	char* manufacturer;
} hid_device_info_t;

static int cfnumber_to_int(CFTypeRef value, int* out) {
	if (!value || CFGetTypeID(value) != CFNumberGetTypeID()) {
		return 0;
	}
	return CFNumberGetValue((CFNumberRef)value, kCFNumberIntType, out);
}

static char* cfstring_to_cstr(CFStringRef value) {
	if (!value || CFGetTypeID(value) != CFStringGetTypeID()) {
		return NULL;
	}
	CFIndex length = CFStringGetLength(value);
	CFIndex maxSize = CFStringGetMaximumSizeForEncoding(length, kCFStringEncodingUTF8) + 1;
	char* buffer = (char*)malloc((size_t)maxSize);
	if (!buffer) {
		return NULL;
	}
	if (!CFStringGetCString(value, buffer, maxSize, kCFStringEncodingUTF8)) {
		free(buffer);
		return NULL;
	}
	return buffer;
}

static int get_int_property(IOHIDDeviceRef device, CFStringRef key, int* out) {
	return cfnumber_to_int(IOHIDDeviceGetProperty(device, key), out);
}

static char* get_string_property(IOHIDDeviceRef device, CFStringRef key) {
	return cfstring_to_cstr((CFStringRef)IOHIDDeviceGetProperty(device, key));
}

static hid_device_info_t* list_hid_devices_matching(int vendorID, int productID, int* out_count) {
	*out_count = 0;

	IOHIDManagerRef manager = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
	if (!manager) {
		return NULL;
	}

	CFMutableDictionaryRef matching = CFDictionaryCreateMutable(kCFAllocatorDefault, 0,
		&kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	if (!matching) {
		CFRelease(manager);
		return NULL;
	}

	CFNumberRef vid = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &vendorID);
	CFNumberRef pid = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &productID);
	CFDictionarySetValue(matching, CFSTR(kIOHIDVendorIDKey), vid);
	CFDictionarySetValue(matching, CFSTR(kIOHIDProductIDKey), pid);
	CFRelease(vid);
	CFRelease(pid);

	IOHIDManagerSetDeviceMatching(manager, matching);
	CFRelease(matching);

	IOHIDManagerScheduleWithRunLoop(manager, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
	IOReturn openResult = IOHIDManagerOpen(manager, kIOHIDOptionsTypeNone);
	if (openResult != kIOReturnSuccess) {
		CFRelease(manager);
		return NULL;
	}

	CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.05, false);

	CFSetRef deviceSet = IOHIDManagerCopyDevices(manager);
	if (!deviceSet) {
		IOHIDManagerClose(manager, kIOHIDOptionsTypeNone);
		CFRelease(manager);
		return NULL;
	}

	CFIndex count = CFSetGetCount(deviceSet);
	if (count <= 0) {
		CFRelease(deviceSet);
		IOHIDManagerClose(manager, kIOHIDOptionsTypeNone);
		CFRelease(manager);
		return NULL;
	}

	const void** values = (const void**)malloc(sizeof(void*) * (size_t)count);
	CFSetGetValues(deviceSet, values);
	hid_device_info_t* infos = (hid_device_info_t*)calloc((size_t)count, sizeof(hid_device_info_t));

	for (CFIndex i = 0; i < count; ++i) {
		IOHIDDeviceRef device = (IOHIDDeviceRef)values[i];
		CFRetain(device);
		infos[i].device = (uintptr_t)device;
		get_int_property(device, CFSTR(kIOHIDVendorIDKey), &infos[i].vendor_id);
		get_int_property(device, CFSTR(kIOHIDProductIDKey), &infos[i].product_id);
		get_int_property(device, CFSTR(kIOHIDPrimaryUsagePageKey), &infos[i].usage_page);
		get_int_property(device, CFSTR(kIOHIDPrimaryUsageKey), &infos[i].usage);
		get_int_property(device, CFSTR(kIOHIDLocationIDKey), &infos[i].location_id);
		infos[i].product = get_string_property(device, CFSTR(kIOHIDProductKey));
		infos[i].manufacturer = get_string_property(device, CFSTR(kIOHIDManufacturerKey));
	}

	free(values);
	CFRelease(deviceSet);
	IOHIDManagerUnscheduleFromRunLoop(manager, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
	IOHIDManagerClose(manager, kIOHIDOptionsTypeNone);
	CFRelease(manager);

	*out_count = (int)count;
	return infos;
}

static void free_hid_devices(hid_device_info_t* infos, int count) {
	if (!infos) {
		return;
	}
	for (int i = 0; i < count; ++i) {
		if (infos[i].product) {
			free(infos[i].product);
		}
		if (infos[i].manufacturer) {
			free(infos[i].manufacturer);
		}
		if (infos[i].device) {
			CFRelease((CFTypeRef)infos[i].device);
		}
	}
	free(infos);
}

static IOReturn open_hid_device(uintptr_t devicePtr) {
	IOHIDDeviceRef device = (IOHIDDeviceRef)devicePtr;
	IOReturn seize = IOHIDDeviceOpen(device, kIOHIDOptionsTypeSeizeDevice);
	if (seize == kIOReturnSuccess) {
		return seize;
	}
	return IOHIDDeviceOpen(device, kIOHIDOptionsTypeNone);
}

static IOReturn close_hid_device(uintptr_t devicePtr) {
	return IOHIDDeviceClose((IOHIDDeviceRef)devicePtr, kIOHIDOptionsTypeNone);
}

static IOReturn send_feature_report(uintptr_t devicePtr, int reportID, const uint8_t* data, int len) {
	return IOHIDDeviceSetReport((IOHIDDeviceRef)devicePtr, kIOHIDReportTypeFeature, reportID, data, len);
}
*/
import "C"

import (
	"encoding/binary"
	"flag"
	"fmt"
	"math"
	"math/bits"
	"net"
	"os"
	"time"
	"unsafe"
)

type config struct {
	ps5IP               string
	sendPort            int
	receivePort         int
	vendorID            int
	productID           int
	absChannel          byte
	tcChannel           byte
	heartbeatIntervalMs int
	statusIntervalMs    int
	disableABS          bool
	disableTC           bool
	startupTest         bool
	verboseHID          bool
	tcToAbsChannel      bool
	dumpAssist          bool
}

type telemetry struct {
	packetID                uint32
	speedKph                float32
	throttlePct             float32
	brakePct                float32
	currentGear             byte
	currentLap              uint16
	flags                   uint16
	inRace                  bool
	isPaused                bool
	tcsFlag                 bool
	frontSlipRatio          float32
	rearSlipRatio           float32
	frontBlockRatio         float32
	rearSpinRatio           float32
	frontTractionLossRatio  float32
	frontBrakeSlipAvg       float32
	frontBrakeSlipMax       float32
	rearBrakeSlipAvg        float32
	frontRearBrakeSlipDelta float32
	absRawPct               float32
	tcRawPct                float32
}

type effectState struct {
	latched   bool
	shapedPct float32
	outputPct float32
}

type absGateState struct {
	onCandidateMs  float32
	offCandidateMs float32
	latched        bool
}

type hidDeviceInfo struct {
	device       uintptr
	vendorID     int
	productID    int
	usagePage    int
	usage        int
	locationID   int
	product      string
	manufacturer string
}

type hprController struct {
	device       hidDeviceInfo
	verbose      bool
	lastCommands map[byte][3]byte
}

func usage() {
	exec := os.Args[0]
	fmt.Fprintf(os.Stderr, "Usage:\n  %s [--ps5-ip 192.168.2.153]\n", exec)
	fmt.Fprintf(os.Stderr, "       [--vid 0x0483] [--pid 0x0525]\n")
	fmt.Fprintf(os.Stderr, "       [--abs-channel 1] [--tc-channel 2]\n")
	fmt.Fprintf(os.Stderr, "       [--disable-abs] [--disable-tc]\n")
	fmt.Fprintf(os.Stderr, "       [--tc-to-abs-channel]\n")
	fmt.Fprintf(os.Stderr, "       [--startup-test] [--verbose-hid]\n")
	fmt.Fprintf(os.Stderr, "       [--dump-assist]\n")
	os.Exit(2)
}

func parseInt(raw string) (int, error) {
	var v int
	var err error
	if len(raw) > 2 && (raw[:2] == "0x" || raw[:2] == "0X") {
		_, err = fmt.Sscanf(raw, "%x", &v)
	} else {
		_, err = fmt.Sscanf(raw, "%d", &v)
	}
	return v, err
}

func parseConfig() config {
	cfg := config{
		ps5IP:               "192.168.2.153",
		sendPort:            33739,
		receivePort:         33740,
		vendorID:            0x0483,
		productID:           0x0525,
		absChannel:          1,
		tcChannel:           2,
		heartbeatIntervalMs: 1000,
		statusIntervalMs:    1000,
	}

	fs := flag.NewFlagSet(os.Args[0], flag.ExitOnError)
	fs.StringVar(&cfg.ps5IP, "ps5-ip", cfg.ps5IP, "")
	fs.IntVar(&cfg.vendorID, "vid", cfg.vendorID, "")
	fs.IntVar(&cfg.productID, "pid", cfg.productID, "")
	var absChannel int
	var tcChannel int
	fs.IntVar(&absChannel, "abs-channel", int(cfg.absChannel), "")
	fs.IntVar(&tcChannel, "tc-channel", int(cfg.tcChannel), "")
	fs.BoolVar(&cfg.disableABS, "disable-abs", false, "")
	fs.BoolVar(&cfg.disableTC, "disable-tc", false, "")
	fs.BoolVar(&cfg.startupTest, "startup-test", false, "")
	fs.BoolVar(&cfg.verboseHID, "verbose-hid", false, "")
	fs.BoolVar(&cfg.tcToAbsChannel, "tc-to-abs-channel", false, "")
	fs.BoolVar(&cfg.dumpAssist, "dump-assist", false, "")
	if err := fs.Parse(os.Args[1:]); err != nil {
		usage()
	}
	if absChannel < 0 || absChannel > 2 || tcChannel < 0 || tcChannel > 2 {
		usage()
	}
	cfg.absChannel = byte(absChannel)
	cfg.tcChannel = byte(tcChannel)
	return cfg
}

func goString(ptr *C.char) string {
	if ptr == nil {
		return ""
	}
	return C.GoString(ptr)
}

func findDevices(vid, pid int) []hidDeviceInfo {
	var count C.int
	infos := C.list_hid_devices_matching(C.int(vid), C.int(pid), &count)
	if infos == nil || count == 0 {
		return nil
	}

	slice := unsafe.Slice((*C.hid_device_info_t)(unsafe.Pointer(infos)), int(count))
	result := make([]hidDeviceInfo, 0, int(count))
	for _, item := range slice {
		result = append(result, hidDeviceInfo{
			device:       uintptr(item.device),
			vendorID:     int(item.vendor_id),
			productID:    int(item.product_id),
			usagePage:    int(item.usage_page),
			usage:        int(item.usage),
			locationID:   int(item.location_id),
			product:      goString(item.product),
			manufacturer: goString(item.manufacturer),
		})
	}
	return result
}

func ioReturnHex(code C.IOReturn) string {
	return fmt.Sprintf("0x%08x", uint32(code))
}

func newHPRController(vendorID, productID int, verbose bool) (*hprController, error) {
	devices := findDevices(vendorID, productID)
	if len(devices) == 0 {
		return nil, fmt.Errorf("no matching HID device found for VID=0x%04x PID=0x%04x", vendorID, productID)
	}
	for i, dev := range devices {
		fmt.Printf("[%d] %s %s usagePage=%d usage=%d location=0x%x\n",
			i, dev.manufacturer, dev.product, dev.usagePage, dev.usage, dev.locationID)
	}

	selected := devices[0]
	for _, dev := range devices {
		if dev.usagePage == 1 && dev.usage == 4 {
			selected = dev
			break
		}
	}

	status := C.open_hid_device(C.uintptr_t(selected.device))
	if status != C.kIOReturnSuccess {
		return nil, fmt.Errorf("failed to open HID device: %s", ioReturnHex(status))
	}
	time.Sleep(150 * time.Millisecond)

	return &hprController{
		device:       selected,
		verbose:      verbose,
		lastCommands: make(map[byte][3]byte),
	}, nil
}

func (h *hprController) Close() {
	if h != nil && h.device.device != 0 {
		C.close_hid_device(C.uintptr_t(h.device.device))
	}
}

func buildFull64(channel, state, frequency, amplitude byte) []byte {
	report := make([]byte, 64)
	report[0] = 0xF1
	report[1] = 0xEC
	report[2] = channel
	report[3] = state
	report[4] = frequency
	report[5] = amplitude
	return report
}

func buildRidF1(channel, state, frequency, amplitude byte) []byte {
	report := make([]byte, 63)
	report[0] = 0xEC
	report[1] = channel
	report[2] = state
	report[3] = frequency
	report[4] = amplitude
	return report
}

func sendFeature(device uintptr, reportID int, payload []byte, verbose bool) C.IOReturn {
	var ptr *C.uint8_t
	if len(payload) > 0 {
		ptr = (*C.uint8_t)(unsafe.Pointer(&payload[0]))
	}
	status := C.send_feature_report(C.uintptr_t(device), C.int(reportID), ptr, C.int(len(payload)))
	if verbose || status != C.kIOReturnSuccess {
		previewLen := 8
		if len(payload) < previewLen {
			previewLen = len(payload)
		}
		fmt.Printf("report id=%d len=%d status=%s payload=% x\n", reportID, len(payload), ioReturnHex(status), payload[:previewLen])
	}
	return status
}

func (h *hprController) Send(channel, state, frequency, amplitude byte) {
	if h == nil {
		return
	}
	command := [3]byte{state, frequency, amplitude}
	if last, ok := h.lastCommands[channel]; ok && last == command {
		return
	}
	h.lastCommands[channel] = command
	if h.verbose {
		fmt.Printf("hid channel=%d state=%d freq=%d amp=%d\n", channel, state, frequency, amplitude)
	}
	sendFeature(h.device.device, 0, buildFull64(channel, state, frequency, amplitude), h.verbose)
	time.Sleep(60 * time.Millisecond)
	sendFeature(h.device.device, 0xF1, buildRidF1(channel, state, frequency, amplitude), h.verbose)
}

func clamp01(v float32) float32 {
	if v < 0 {
		return 0
	}
	if v > 1 {
		return 1
	}
	return v
}

func mapRangeClamped(value, inMin, inMax, outMin, outMax float32) float32 {
	if inMax <= inMin {
		return outMin
	}
	ratio := clamp01((value - inMin) / (inMax - inMin))
	return outMin + ((outMax - outMin) * ratio)
}

func moveTowards(current, target, maxStep float32) float32 {
	if target > current {
		if current+maxStep < target {
			return current + maxStep
		}
		return target
	}
	if current-maxStep > target {
		return current - maxStep
	}
	return target
}

func loadLE32(data []byte, offset int) uint32 {
	return binary.LittleEndian.Uint32(data[offset : offset+4])
}

func loadLE16(data []byte, offset int) uint16 {
	return binary.LittleEndian.Uint16(data[offset : offset+2])
}

func loadFloat32(data []byte, offset int) float32 {
	return math.Float32frombits(loadLE32(data, offset))
}

func salsa20Block(key, nonce []byte, counter uint64) [64]byte {
	sigma := [4]uint32{0x61707865, 0x3320646e, 0x79622d32, 0x6b206574}
	var state [16]uint32
	var working [16]uint32

	state[0] = sigma[0]
	state[1] = loadLE32(key, 0)
	state[2] = loadLE32(key, 4)
	state[3] = loadLE32(key, 8)
	state[4] = loadLE32(key, 12)
	state[5] = sigma[1]
	state[6] = loadLE32(nonce, 0)
	state[7] = loadLE32(nonce, 4)
	state[8] = uint32(counter & 0xffffffff)
	state[9] = uint32((counter >> 32) & 0xffffffff)
	state[10] = sigma[2]
	state[11] = loadLE32(key, 16)
	state[12] = loadLE32(key, 20)
	state[13] = loadLE32(key, 24)
	state[14] = loadLE32(key, 28)
	state[15] = sigma[3]

	working = state
	for i := 0; i < 10; i++ {
		working[4] ^= bits.RotateLeft32(working[0]+working[12], 7)
		working[8] ^= bits.RotateLeft32(working[4]+working[0], 9)
		working[12] ^= bits.RotateLeft32(working[8]+working[4], 13)
		working[0] ^= bits.RotateLeft32(working[12]+working[8], 18)

		working[9] ^= bits.RotateLeft32(working[5]+working[1], 7)
		working[13] ^= bits.RotateLeft32(working[9]+working[5], 9)
		working[1] ^= bits.RotateLeft32(working[13]+working[9], 13)
		working[5] ^= bits.RotateLeft32(working[1]+working[13], 18)

		working[14] ^= bits.RotateLeft32(working[10]+working[6], 7)
		working[2] ^= bits.RotateLeft32(working[14]+working[10], 9)
		working[6] ^= bits.RotateLeft32(working[2]+working[14], 13)
		working[10] ^= bits.RotateLeft32(working[6]+working[2], 18)

		working[3] ^= bits.RotateLeft32(working[15]+working[11], 7)
		working[7] ^= bits.RotateLeft32(working[3]+working[15], 9)
		working[11] ^= bits.RotateLeft32(working[7]+working[3], 13)
		working[15] ^= bits.RotateLeft32(working[11]+working[7], 18)

		working[1] ^= bits.RotateLeft32(working[0]+working[3], 7)
		working[2] ^= bits.RotateLeft32(working[1]+working[0], 9)
		working[3] ^= bits.RotateLeft32(working[2]+working[1], 13)
		working[0] ^= bits.RotateLeft32(working[3]+working[2], 18)

		working[6] ^= bits.RotateLeft32(working[5]+working[4], 7)
		working[7] ^= bits.RotateLeft32(working[6]+working[5], 9)
		working[4] ^= bits.RotateLeft32(working[7]+working[6], 13)
		working[5] ^= bits.RotateLeft32(working[4]+working[7], 18)

		working[11] ^= bits.RotateLeft32(working[10]+working[9], 7)
		working[8] ^= bits.RotateLeft32(working[11]+working[10], 9)
		working[9] ^= bits.RotateLeft32(working[8]+working[11], 13)
		working[10] ^= bits.RotateLeft32(working[9]+working[8], 18)

		working[12] ^= bits.RotateLeft32(working[15]+working[14], 7)
		working[13] ^= bits.RotateLeft32(working[12]+working[15], 9)
		working[14] ^= bits.RotateLeft32(working[13]+working[12], 13)
		working[15] ^= bits.RotateLeft32(working[14]+working[13], 18)
	}

	var out [64]byte
	for i := 0; i < 16; i++ {
		word := working[i] + state[i]
		binary.LittleEndian.PutUint32(out[i*4:(i+1)*4], word)
	}
	return out
}

func decryptGT7Packet(packet []byte) ([]byte, bool) {
	if len(packet) < 0x44 {
		return nil, false
	}
	key := []byte{
		0x53, 0x69, 0x6d, 0x75, 0x6c, 0x61, 0x74, 0x6f,
		0x72, 0x20, 0x49, 0x6e, 0x74, 0x65, 0x72, 0x66,
		0x61, 0x63, 0x65, 0x20, 0x50, 0x61, 0x63, 0x6b,
		0x65, 0x74, 0x20, 0x47, 0x54, 0x37, 0x20, 0x76,
	}
	iv1 := loadLE32(packet, 0x40)
	iv2 := iv1 ^ 0xDEADBEAF
	nonce := []byte{
		byte(iv2), byte(iv2 >> 8), byte(iv2 >> 16), byte(iv2 >> 24),
		byte(iv1), byte(iv1 >> 8), byte(iv1 >> 16), byte(iv1 >> 24),
	}

	out := make([]byte, len(packet))
	var counter uint64
	for offset := 0; offset < len(packet); offset += 64 {
		stream := salsa20Block(key, nonce, counter)
		counter++
		chunk := len(packet) - offset
		if chunk > 64 {
			chunk = 64
		}
		for i := 0; i < chunk; i++ {
			out[offset+i] = packet[offset+i] ^ stream[i]
		}
	}
	if loadLE32(out, 0) != 0x47375330 {
		return nil, false
	}
	return out, true
}

func parseTelemetry(data []byte) (telemetry, bool) {
	if len(data) < 0x128 {
		return telemetry{}, false
	}
	var t telemetry
	t.packetID = loadLE32(data, 0x70)
	t.currentLap = loadLE16(data, 0x74)
	t.speedKph = loadFloat32(data, 0x4C) * 3.6
	t.throttlePct = float32(data[0x91]) / 2.55
	t.brakePct = float32(data[0x92]) / 2.55
	t.currentGear = data[0x90] & 0x0F

	flags := loadLE16(data, 0x8E)
	t.flags = flags
	t.inRace = (flags & (1 << 0)) != 0
	t.isPaused = (flags & (1 << 1)) != 0
	t.tcsFlag = (flags & (1 << 11)) != 0

	tyreDiameterFL := loadFloat32(data, 0xB4)
	tyreDiameterFR := loadFloat32(data, 0xB8)
	tyreDiameterRL := loadFloat32(data, 0xBC)
	tyreDiameterRR := loadFloat32(data, 0xC0)

	wheelFL := float32(math.Abs(float64(3.6 * tyreDiameterFL * loadFloat32(data, 0xA4))))
	wheelFR := float32(math.Abs(float64(3.6 * tyreDiameterFR * loadFloat32(data, 0xA8))))
	wheelRL := float32(math.Abs(float64(3.6 * tyreDiameterRL * loadFloat32(data, 0xAC))))
	wheelRR := float32(math.Abs(float64(3.6 * tyreDiameterRR * loadFloat32(data, 0xB0))))

	carSpeedRef := t.speedKph
	if carSpeedRef < 1 {
		carSpeedRef = 1
	}
	flRatio := wheelFL / carSpeedRef
	frRatio := wheelFR / carSpeedRef
	rlRatio := wheelRL / carSpeedRef
	rrRatio := wheelRR / carSpeedRef
	t.frontSlipRatio = (flRatio + frRatio) * 0.5
	t.rearSlipRatio = (rlRatio + rrRatio) * 0.5
	t.frontBlockRatio = clamp01(1 - t.frontSlipRatio)
	t.rearSpinRatio = clamp01(t.rearSlipRatio - 1)
	t.frontTractionLossRatio = maxf(0, t.rearSlipRatio-t.frontSlipRatio)

	flBrakeSlip := clamp01(1 - flRatio)
	frBrakeSlip := clamp01(1 - frRatio)
	rlBrakeSlip := clamp01(1 - rlRatio)
	rrBrakeSlip := clamp01(1 - rrRatio)
	t.frontBrakeSlipAvg = (flBrakeSlip + frBrakeSlip) * 0.5
	t.frontBrakeSlipMax = maxf(flBrakeSlip, frBrakeSlip)
	t.rearBrakeSlipAvg = (rlBrakeSlip + rrBrakeSlip) * 0.5
	t.frontRearBrakeSlipDelta = maxf(0, t.frontBrakeSlipAvg-t.rearBrakeSlipAvg)

	// Treat the strongest front wheel as the primary ABS clue, then use
	// front-axle average and front-vs-rear delta as supporting evidence.
	absEligible := t.inRace &&
		!t.isPaused &&
		t.speedKph >= 18 &&
		t.throttlePct < 12 &&
		t.brakePct > 90 &&
		t.frontBrakeSlipMax >= 0.06 &&
		(t.frontBrakeSlipAvg >= 0.03 || t.frontRearBrakeSlipDelta >= 0.012)
	if absEligible {
		absBrakeFactor := clamp01((t.brakePct - 90) / 10)
		absMaxFactor := clamp01((t.frontBrakeSlipMax - 0.04) / 0.18)
		absAvgFactor := clamp01((t.frontBrakeSlipAvg - 0.025) / 0.16)
		absDeltaFactor := clamp01((t.frontRearBrakeSlipDelta - 0.01) / 0.12)
		absSupportFactor := maxf(absAvgFactor, absDeltaFactor)
		absEvidence := clamp01((0.7 * absMaxFactor) + (0.3 * absSupportFactor))
		t.absRawPct = 100 * clamp01(absEvidence*(0.6+(0.4*absBrakeFactor)))
	}

	tcEligible := t.inRace && !t.isPaused && t.tcsFlag && t.speedKph >= 5
	if tcEligible {
		t.tcRawPct = 100
	}
	return t, true
}

func updateEffect(state *effectState, rawPct float32, triggerOn, triggerOff bool, riseRate, fallRate, pulseHz, pulseBase, dt float32, now time.Time) {
	if !state.latched && triggerOn {
		state.latched = true
	} else if state.latched && triggerOff {
		state.latched = false
	}

	target := float32(0)
	if state.latched {
		target = rawPct
	}
	maxStep := fallRate * dt
	if target >= state.shapedPct {
		maxStep = riseRate * dt
	}
	state.shapedPct = moveTowards(state.shapedPct, target, maxStep)

	if state.latched && state.shapedPct > 0 {
		shapedNorm := clamp01(state.shapedPct / 100)
		phase := float32(2*math.Pi) * pulseHz * float32(now.UnixNano()) / 1_000_000_000
		pulse := 0.5 + (0.5 * float32(math.Sin(float64(phase))))
		dynamic := maxf(0, 1-pulseBase)
		state.outputPct = 100 * clamp01(shapedNorm*(pulseBase+(dynamic*pulse)))
	} else {
		state.outputPct = 0
	}
}

func updateAbsGate(state *absGateState, t telemetry, effectsEnabled bool, dt float32) {
	candidateOn := effectsEnabled &&
		t.brakePct > 90 &&
		t.throttlePct < 12 &&
		t.speedKph >= 18 &&
		t.frontBrakeSlipMax >= 0.06 &&
		(t.frontBrakeSlipAvg >= 0.03 || t.frontRearBrakeSlipDelta >= 0.012) &&
		t.absRawPct >= 6

	candidateOff := !effectsEnabled ||
		t.brakePct < 84 ||
		t.speedKph < 8 ||
		t.frontBrakeSlipMax < 0.025 ||
		(t.frontBrakeSlipAvg < 0.015 && t.frontRearBrakeSlipDelta < 0.006) ||
		t.absRawPct <= 1.5

	if candidateOn {
		state.onCandidateMs += dt * 1000
	} else {
		state.onCandidateMs = 0
	}
	if candidateOff {
		state.offCandidateMs += dt * 1000
	} else {
		state.offCandidateMs = 0
	}

	if !state.latched && state.onCandidateMs >= 20 {
		state.latched = true
		state.offCandidateMs = 0
	} else if state.latched && state.offCandidateMs >= 20 {
		state.latched = false
		state.onCandidateMs = 0
	}
}

func makeAbsCommand(outputPct float32) (byte, byte, byte) {
	if outputPct < 6 {
		return 0, 0, 0
	}
	outputNorm := clamp01(outputPct / 100)
	frequency := byte(math.Round(float64(mapRangeClamped(outputPct, 0, 100, 18, 34))))
	// Make weak ABS chatter lighter, while strong ABS ramps up aggressively.
	amplitudeCurve := outputNorm * outputNorm
	amplitude := byte(math.Round(float64(mapRangeClamped(amplitudeCurve, 0, 1, 30, 100))))
	return 1, frequency, amplitude
}

func makeTCCommand(outputPct float32) (byte, byte, byte) {
	if outputPct < 6 {
		return 0, 0, 0
	}
	frequency := byte(math.Round(float64(mapRangeClamped(outputPct, 0, 100, 12, 42))))
	amplitude := byte(math.Round(float64(mapRangeClamped(outputPct, 0, 100, 24, 100))))
	return 1, frequency, amplitude
}

func strongerCommand(a, b [3]byte) [3]byte {
	if a[0] == 0 {
		return b
	}
	if b[0] == 0 {
		return a
	}
	if a[2] >= b[2] {
		return a
	}
	return b
}

func hexWindow(data []byte, start, endInclusive int) string {
	if len(data) <= endInclusive {
		return "packet-too-short"
	}
	out := ""
	for i := start; i <= endInclusive; i++ {
		if i > start {
			out += " "
		}
		out += fmt.Sprintf("%02X:%02X", i, data[i])
	}
	return out
}

func maxf(a, b float32) float32 {
	if a > b {
		return a
	}
	return b
}

func sendHeartbeat(conn *net.UDPConn, dst *net.UDPAddr) {
	_, _ = conn.WriteToUDP([]byte{'A'}, dst)
}

func main() {
	cfg := parseConfig()

	var hpr *hprController
	var err error
	if cfg.dumpAssist {
		fmt.Println("Assist dump mode: HPR output disabled. Change TC level in GT7 and watch stable byte changes.")
	} else {
		hpr, err = newHPRController(cfg.vendorID, cfg.productID, cfg.verboseHID)
		if err != nil {
			fmt.Fprintln(os.Stderr, err)
			os.Exit(1)
		}
		defer hpr.Close()
	}

	if cfg.startupTest && hpr != nil {
		hpr.Send(cfg.absChannel, 1, 26, 40)
		time.Sleep(350 * time.Millisecond)
		hpr.Send(cfg.absChannel, 0, 0, 0)
		if !cfg.disableTC {
			tcTestChannel := cfg.tcChannel
			if cfg.tcToAbsChannel {
				tcTestChannel = cfg.absChannel
			}
			time.Sleep(150 * time.Millisecond)
			hpr.Send(tcTestChannel, 1, 32, 45)
			time.Sleep(350 * time.Millisecond)
			hpr.Send(tcTestChannel, 0, 0, 0)
		}
	}

	listenAddr := &net.UDPAddr{IP: net.IPv4zero, Port: cfg.receivePort}
	conn, err := net.ListenUDP("udp4", listenAddr)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	defer conn.Close()

	dst := &net.UDPAddr{IP: net.ParseIP(cfg.ps5IP).To4(), Port: cfg.sendPort}
	if dst.IP == nil {
		fmt.Fprintln(os.Stderr, "invalid PS5 IPv4:", cfg.ps5IP)
		os.Exit(1)
	}

	fmt.Printf("GT7 bridge started. PS5=%s receivePort=%d ABS->channel %d TC->channel %d\n",
		cfg.ps5IP, cfg.receivePort, cfg.absChannel, cfg.tcChannel)

	lastHeartbeatAt := time.Now()
	lastStatusAt := lastHeartbeatAt
	lastPacketAt := lastHeartbeatAt
	lastTickAt := time.Now()
	var absState effectState
	var absGate absGateState
	var tcState effectState
	var latest telemetry
	var lastAssistDump []byte
	var lastAssistDumpAt time.Time

	sendHeartbeat(conn, dst)

	buffer := make([]byte, 512)
	for {
		now := time.Now()
		if now.Sub(lastHeartbeatAt) >= time.Duration(cfg.heartbeatIntervalMs)*time.Millisecond {
			sendHeartbeat(conn, dst)
			lastHeartbeatAt = now
		}

		_ = conn.SetReadDeadline(time.Now().Add(100 * time.Millisecond))
		n, _, err := conn.ReadFromUDP(buffer)
		if err == nil && n > 0 {
			packet := append([]byte(nil), buffer[:n]...)
			if decrypted, ok := decryptGT7Packet(packet); ok {
				if parsed, ok := parseTelemetry(decrypted); ok {
					latest = parsed
					lastPacketAt = time.Now()
					if cfg.dumpAssist && len(decrypted) > 0xA0 && time.Since(lastAssistDumpAt) >= 250*time.Millisecond {
						window := append([]byte(nil), decrypted[0x80:0xA1]...)
						changed := len(window) != len(lastAssistDump)
						if !changed {
							for i := range window {
								if window[i] != lastAssistDump[i] {
									changed = true
									break
								}
							}
						}
						if changed {
							fmt.Printf("pkt=%d flags=0x%04X tcsFlag=%d gear=%d throttle=%.1f brake=%.1f bytes[%s]\n",
								latest.packetID, latest.flags, boolToInt(latest.tcsFlag), latest.currentGear,
								latest.throttlePct, latest.brakePct, hexWindow(decrypted, 0x80, 0xA0))
							lastAssistDump = window
							lastAssistDumpAt = time.Now()
						}
					}
				}
			}
		}

		now = time.Now()
		dt := float32(now.Sub(lastTickAt).Seconds())
		if dt < 0.001 {
			dt = 0.001
		}
		if dt > 0.1 {
			dt = 0.1
		}
		lastTickAt = now

		packetAge := time.Since(lastPacketAt)
		effectTelemetry := latest
		if packetAge > 1500*time.Millisecond {
			effectTelemetry = telemetry{}
		}

		effectsEnabled := effectTelemetry.inRace && !effectTelemetry.isPaused
		updateAbsGate(&absGate, effectTelemetry, effectsEnabled, dt)
		updateEffect(&absState, ternaryFloat(absGate.latched, effectTelemetry.absRawPct, 0), absGate.latched, !absGate.latched, 650, 900, 9, 0.18, dt, now)
		updateEffect(&tcState, ternaryFloat(effectsEnabled, effectTelemetry.tcRawPct, 0), effectsEnabled && effectTelemetry.tcsFlag && effectTelemetry.speedKph >= 5, !effectsEnabled || !effectTelemetry.tcsFlag || effectTelemetry.speedKph < 3, 500, 220, 16, 0.35, dt, now)

		if !cfg.disableABS {
			absStateByte, absFreq, absAmp := makeAbsCommand(absState.outputPct)
			tcChannel := cfg.tcChannel
			if cfg.tcToAbsChannel {
				tcChannel = cfg.absChannel
			}
			if cfg.tcToAbsChannel && !cfg.disableTC && tcChannel == cfg.absChannel {
				tcStateByte, tcFreq, tcAmp := makeTCCommand(tcState.outputPct)
				merged := strongerCommand([3]byte{absStateByte, absFreq, absAmp}, [3]byte{tcStateByte, tcFreq, tcAmp})
				if hpr != nil {
					hpr.Send(cfg.absChannel, merged[0], merged[1], merged[2])
				}
			} else if hpr != nil {
				hpr.Send(cfg.absChannel, absStateByte, absFreq, absAmp)
			}
		}

		if !cfg.disableTC {
			tcStateByte, tcFreq, tcAmp := makeTCCommand(tcState.outputPct)
			tcChannel := cfg.tcChannel
			if cfg.tcToAbsChannel {
				tcChannel = cfg.absChannel
			}
			if !(cfg.tcToAbsChannel && !cfg.disableABS && tcChannel == cfg.absChannel) && hpr != nil {
				hpr.Send(tcChannel, tcStateByte, tcFreq, tcAmp)
			}
		}

		if time.Since(lastStatusAt) >= time.Duration(cfg.statusIntervalMs)*time.Millisecond {
			fmt.Printf("pkt=%d speed=%.1f brake=%.1f throttle=%.1f tcsFlag=%d fSlip=%.3f frDelta=%.3f fMax=%.3f rSpin=%.3f absRaw=%.1f absOn=%d absOut=%.1f tcRaw=%.1f tcOut=%.1f age=%dms\n",
				latest.packetID,
				latest.speedKph,
				latest.brakePct,
				latest.throttlePct,
				boolToInt(latest.tcsFlag),
				latest.frontBrakeSlipAvg,
				latest.frontRearBrakeSlipDelta,
				latest.frontBrakeSlipMax,
				latest.rearSpinRatio,
				latest.absRawPct,
				boolToInt(absGate.latched),
				absState.outputPct,
				latest.tcRawPct,
				tcState.outputPct,
				packetAge.Milliseconds(),
			)
			lastStatusAt = time.Now()
		}
	}
}

func boolToInt(v bool) int {
	if v {
		return 1
	}
	return 0
}

func ternaryFloat(cond bool, a, b float32) float32 {
	if cond {
		return a
	}
	return b
}
