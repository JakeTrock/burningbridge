import Foundation
import CoreMedia
import CoreMediaIO
import CoreVideo
import os.log

private let logger = Logger(subsystem: "com.burningbridge.camera", category: "CMIOExtension")

final class BBCameraStreamSource: NSObject, CMIOExtensionStreamSource {
    private(set) var stream: CMIOExtensionStream!
    private weak var device: CMIOExtensionDevice?
    private let _formats: [CMIOExtensionStreamFormat]
    private let stateLock = NSLock()
    private var activeFormatIndex: Int = 0
    private var isStreaming = false
    private var captureThread: Thread?

    struct VideoMode {
        let width: Int32
        let height: Int32
        let frameDuration: CMTime
    }

    private let modes: [VideoMode] = [
        VideoMode(width: 1920, height: 1080, frameDuration: CMTime(value: 1001, timescale: 30000)), // 1080p/i 16:9 square-pixel HD
        VideoMode(width: 1440, height: 1080, frameDuration: CMTime(value: 1001, timescale: 30000)), // Native HDV 1080i anamorphic
        VideoMode(width: 1280, height: 720,  frameDuration: CMTime(value: 1001, timescale: 60000)), // Native HDV 720p60
        VideoMode(width: 720,  height: 480,  frameDuration: CMTime(value: 1001, timescale: 30000)), // Native DV25 NTSC
        VideoMode(width: 720,  height: 576,  frameDuration: CMTime(value: 1,    timescale: 25)),    // Native DV25 PAL
    ]

    init(localizedName: String, streamID: UUID, device: CMIOExtensionDevice) {
        self.device = device
        var builtFormats: [CMIOExtensionStreamFormat] = []
        for m in modes {
            var desc: CMFormatDescription?
            CMVideoFormatDescriptionCreate(
                allocator: kCFAllocatorDefault,
                codecType: kCVPixelFormatType_422YpCbCr8,
                width: m.width,
                height: m.height,
                extensions: nil,
                formatDescriptionOut: &desc
            )
            if let desc {
                builtFormats.append(
                    CMIOExtensionStreamFormat(
                        formatDescription: desc,
                        maxFrameDuration: m.frameDuration,
                        minFrameDuration: m.frameDuration,
                        validFrameDurations: nil
                    )
                )
            }
        }
        self._formats = builtFormats
        super.init()
        self.stream = CMIOExtensionStream(
            localizedName: localizedName,
            streamID: streamID,
            direction: .source,
            clockType: .hostTime,
            source: self
        )
    }

    var formats: [CMIOExtensionStreamFormat] { _formats }

    var availableProperties: Set<CMIOExtensionProperty> {
        [.streamActiveFormatIndex, .streamFrameDuration]
    }

    func streamProperties(forProperties properties: Set<CMIOExtensionProperty>) throws -> CMIOExtensionStreamProperties {
        let props = CMIOExtensionStreamProperties(dictionary: [:])
        stateLock.lock()
        let idx = activeFormatIndex
        stateLock.unlock()

        if properties.contains(.streamActiveFormatIndex) {
            props.activeFormatIndex = idx
        }
        if properties.contains(.streamFrameDuration) {
            props.frameDuration = modes[idx].frameDuration
        }
        return props
    }

    func setStreamProperties(_ streamProperties: CMIOExtensionStreamProperties) throws {
        if let idx = streamProperties.activeFormatIndex, idx >= 0 && idx < modes.count {
            stateLock.lock()
            activeFormatIndex = idx
            stateLock.unlock()
        }
    }

    func authorizedToStartStream(for client: CMIOExtensionClient) -> Bool {
        true
    }

    func startStream() throws {
        stateLock.lock()
        if isStreaming {
            stateLock.unlock()
            return
        }
        isStreaming = true
        let thread = Thread { [weak self] in
            self?.runCaptureLoop()
        }
        thread.name = "com.burningbridge.cmio.capture"
        thread.qualityOfService = .userInteractive
        captureThread = thread
        stateLock.unlock()
        thread.start()
    }

    func stopStream() throws {
        stateLock.lock()
        isStreaming = false
        captureThread = nil
        stateLock.unlock()
    }

    private func shouldContinueStreaming() -> Bool {
        stateLock.lock()
        defer { stateLock.unlock() }
        return isStreaming
    }

    private func currentMode() -> VideoMode {
        stateLock.lock()
        defer { stateLock.unlock() }
        return modes[activeFormatIndex]
    }

    private func emitPixelBuffer(_ pixelBuffer: CVPixelBuffer, duration: CMTime, discontinuity: Bool) {
        let now = CMClockGetTime(CMClockGetHostTimeClock())
        guard let sb = BBVideoDecoder.makeCMSampleBuffer(
            pixelBuffer: pixelBuffer,
            presentationTime: now,
            duration: duration
        ) else { return }
        let hostNs = UInt64(CMTimeGetSeconds(now) * 1_000_000_000.0)
        stream.send(
            sb,
            discontinuity: discontinuity ? [.time] : [],
            hostTimeInNanoseconds: hostNs
        )
    }

    private func runCaptureLoop() {
        let demux = BBIEC61883Demuxer()
        let decoder = BBVideoDecoder()
        var session: BBSession?
        var lastLiveFrameTime = Date.distantPast
        var lastReconnectTry = Date.distantPast
        var standbyPhase = 0
        var firstLiveAfterStandby = true

        while shouldContinueStreaming() {
            autoreleasepool {
                if session == nil && Date().timeIntervalSince(lastReconnectTry) >= 1.0 {
                    lastReconnectTry = Date()
                    if let transport = try? BBAutoTransport.openPreferred(),
                       let s = try? BBSession(transport: transport) {
                        logger.info("Connected to BurningBridge via \(transport.transportName, privacy: .public)")
                        demux.reset()
                        s.onIsochPacket = { [weak self] pkt in
                            guard let self else { return }
                            let frames = demux.feed1394IsochPacket(pkt)
                            guard !frames.isEmpty else { return }
                            let mode = self.currentMode()
                            for f in frames {
                                if let (decoded, dur) = decoder.decode(f) {
                                    let conformed = decoder.conformPixelBuffer(
                                        decoded,
                                        targetWidth: mode.width,
                                        targetHeight: mode.height
                                    )
                                    self.emitPixelBuffer(conformed, duration: dur, discontinuity: firstLiveAfterStandby)
                                    firstLiveAfterStandby = false
                                    lastLiveFrameTime = Date()
                                }
                            }
                        }
                        try? s.startCMPStream()
                        session = s
                    }
                }

                if let s = session {
                    do {
                        let got = try s.pumpIncoming(maxBytes: 65536)
                        if got == 0 {
                            usleep(1500)
                        }
                    } catch {
                        logger.error("Transport disconnected: \(error.localizedDescription, privacy: .public)")
                        s.close()
                        session = nil
                        firstLiveAfterStandby = true
                    }
                } else {
                    usleep(15_000)
                }

                // Keep camera clients responsive at ~15 fps with a subtle standby frame until 1394 video arrives.
                if Date().timeIntervalSince(lastLiveFrameTime) >= 0.25 {
                    let mode = currentMode()
                    if let pb = BBVideoDecoder.makeStandbyPixelBuffer(
                        width: Int(mode.width),
                        height: Int(mode.height),
                        pulsePhase: standbyPhase
                    ) {
                        emitPixelBuffer(pb, duration: CMTime(value: 1, timescale: 15), discontinuity: !firstLiveAfterStandby)
                        firstLiveAfterStandby = true
                        standbyPhase &+= 1
                        lastLiveFrameTime = Date().addingTimeInterval(-0.184) // ~66 ms until next standby frame
                    }
                }
            }
        }

        if let s = session {
            try? s.stopCMPStream()
            s.close()
        }
        decoder.invalidate()
    }
}

final class BBCameraDeviceSource: NSObject, CMIOExtensionDeviceSource {
    private(set) var device: CMIOExtensionDevice!
    private var streamSource: BBCameraStreamSource!

    init(localizedName: String) {
        super.init()
        let deviceID = UUID(uuidString: "B8139400-4657-4430-8000-4255524E4252")!
        let streamID = UUID(uuidString: "B8139401-4657-4430-8000-4255524E4252")!
        self.device = CMIOExtensionDevice(
            localizedName: localizedName,
            deviceID: deviceID,
            legacyDeviceID: "com.burningbridge.camera.fw400",
            source: self
        )
        self.streamSource = BBCameraStreamSource(
            localizedName: "BurningBridge 1394a HDV/DV Stream",
            streamID: streamID,
            device: self.device
        )
        try? self.device.addStream(self.streamSource.stream)
    }

    var availableProperties: Set<CMIOExtensionProperty> {
        [.deviceTransportType, .deviceModel]
    }

    func deviceProperties(forProperties properties: Set<CMIOExtensionProperty>) throws -> CMIOExtensionDeviceProperties {
        let props = CMIOExtensionDeviceProperties(dictionary: [:])
        if properties.contains(.deviceTransportType) {
            // kIOAudioDeviceTransportTypeFireWire ('1394' = 0x31333934)
            props.transportType = 0x3133_3934
        }
        if properties.contains(.deviceModel) {
            props.model = "BurningBridge IEEE 1394a FW400 Bridge"
        }
        return props
    }

    func setDeviceProperties(_ deviceProperties: CMIOExtensionDeviceProperties) throws {}
}

final class BBCameraProviderSource: NSObject, CMIOExtensionProviderSource {
    private(set) var provider: CMIOExtensionProvider!
    private var deviceSource: BBCameraDeviceSource!

    init(clientQueue: DispatchQueue?) {
        super.init()
        self.provider = CMIOExtensionProvider(source: self, clientQueue: clientQueue)
        self.deviceSource = BBCameraDeviceSource(localizedName: "BurningBridge FireWire Camera")
        try? self.provider.addDevice(self.deviceSource.device)
    }

    func connect(to client: CMIOExtensionClient) throws {}
    func disconnect(from client: CMIOExtensionClient) {}

    var availableProperties: Set<CMIOExtensionProperty> {
        [.providerManufacturer]
    }

    func providerProperties(forProperties properties: Set<CMIOExtensionProperty>) throws -> CMIOExtensionProviderProperties {
        let props = CMIOExtensionProviderProperties(dictionary: [:])
        if properties.contains(.providerManufacturer) {
            props.manufacturer = "BurningBridge"
        }
        return props
    }

    func setProviderProperties(_ providerProperties: CMIOExtensionProviderProperties) throws {}
}
