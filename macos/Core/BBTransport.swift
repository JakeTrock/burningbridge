import Foundation
import Darwin
import IOKit

public protocol BBTransport: AnyObject {
    var transportName: String { get }
    func write(_ data: Data) throws
    func readAvailable(maxBytes: Int) throws -> Data
    func resetRx()
    func close()
}

/// Zero-copy shared-memory DriverKit IOUserClient transport talking to `BurningBridgeUSBDriver.dext`.
public final class BBDextTransport: BBTransport {
    public let transportName = "USBDriverKit (.dext SPSC Ring)"

    private var connect: io_connect_t = IO_OBJECT_NULL
    private var mapAddr: mach_vm_address_t = 0
    private var mapSize: mach_vm_size_t = 0
    private var ringPtr: UnsafeMutablePointer<BBSharedRing>?

    public init() throws {
        guard let service = Self.findMatchingDextService() else {
            throw BBError.noDeviceFound
        }
        defer { IOObjectRelease(service) }

        var conn: io_connect_t = IO_OBJECT_NULL
        let openKr = IOServiceOpen(service, mach_task_self_, 0, &conn)
        guard openKr == KERN_SUCCESS, conn != IO_OBJECT_NULL else {
            throw BBError.ioFailure(String(format: "IOServiceOpen failed (0x%08X)", openKr))
        }
        self.connect = conn

        var addr: mach_vm_address_t = 0
        var size: mach_vm_size_t = 0
        let mapKr = IOConnectMapMemory64(
            conn,
            UInt32(kBBMemoryTypeRxRing),
            mach_task_self_,
            &addr,
            &size,
            IOOptionBits(kIOMapAnywhere)
        )
        guard mapKr == KERN_SUCCESS,
              addr != 0,
              size >= mach_vm_size_t(MemoryLayout<BBSharedRing>.size),
              let ptr = UnsafeMutablePointer<BBSharedRing>(bitPattern: UInt(addr)),
              ptr.pointee.magic == UInt32(kBBSharedRingMagic) else {
            IOServiceClose(conn)
            self.connect = IO_OBJECT_NULL
            throw BBError.ioFailure(String(format: "IOConnectMapMemory64 failed (0x%08X)", mapKr))
        }

        self.mapAddr = addr
        self.mapSize = size
        self.ringPtr = ptr

        var runScalar: UInt64 = 1
        _ = IOConnectCallScalarMethod(conn, UInt32(kBBMethodSetStreamRunning.rawValue), &runScalar, 1, nil, nil)
    }

    deinit {
        close()
    }

    private static func findMatchingDextService() -> io_service_t? {
        guard let matching = IOServiceMatching("IOUserService") else { return nil }
        var iter: io_iterator_t = IO_OBJECT_NULL
        guard IOServiceGetMatchingServices(kIOMainPortDefault, matching, &iter) == KERN_SUCCESS else {
            return nil
        }
        defer { IOObjectRelease(iter) }

        while true {
            let svc = IOIteratorNext(iter)
            if svc == IO_OBJECT_NULL { break }
            if let userClass = IORegistryEntryCreateCFProperty(
                svc, "IOUserClass" as CFString, kCFAllocatorDefault, 0
            )?.takeRetainedValue() as? String,
               userClass == "BurningBridgeUSBDriver" {
                return svc
            }
            IOObjectRelease(svc)
        }
        return nil
    }

    public func write(_ data: Data) throws {
        guard connect != IO_OBJECT_NULL else { throw BBError.ioFailure("DriverKit connection closed") }
        let kr = data.withUnsafeBytes { rawBuf -> kern_return_t in
            guard let base = rawBuf.baseAddress else { return KERN_INVALID_ARGUMENT }
            return IOConnectCallStructMethod(
                connect,
                UInt32(kBBMethodSendCommand.rawValue),
                base,
                data.count,
                nil,
                nil
            )
        }
        guard kr == KERN_SUCCESS else {
            throw BBError.ioFailure(String(format: "kBBMethodSendCommand failed (0x%08X)", kr))
        }
    }

    public func readAvailable(maxBytes: Int) throws -> Data {
        guard let ring = ringPtr, maxBytes > 0 else { return Data() }
        let avail = Int(bb_ring_available_read(ring))
        guard avail > 0 else { return Data() }
        let want = min(avail, maxBytes)
        var out = Data(count: want)
        let got = out.withUnsafeMutableBytes { rawBuf -> Int in
            guard let dst = rawBuf.baseAddress?.assumingMemoryBound(to: UInt8.self) else { return 0 }
            return Int(bb_ring_read(ring, dst, UInt32(want)))
        }
        if got < want { out.removeSubrange(got..<want) }
        return out
    }

    public func resetRx() {
        if let ring = ringPtr {
            bb_ring_reset(ring)
        } else if connect != IO_OBJECT_NULL {
            _ = IOConnectCallScalarMethod(connect, UInt32(kBBMethodResetRing.rawValue), nil, 0, nil, nil)
        }
    }

    public func close() {
        if connect != IO_OBJECT_NULL {
            if mapAddr != 0 {
                IOConnectUnmapMemory64(connect, UInt32(kBBMemoryTypeRxRing), mach_task_self_, mapAddr)
                mapAddr = 0
                mapSize = 0
                ringPtr = nil
            }
            IOServiceClose(connect)
            connect = IO_OBJECT_NULL
        }
    }
}

/// Userspace POSIX raw CDC-ACM fallback (`/dev/cu.usbmodem*`) when Apple's gated USB DriverKit entitlement isn't active.
public final class BBCDCSerialTransport: BBTransport {
    public let devicePath: String
    public var transportName: String { "Userspace CDC (\(devicePath))" }

    private var fd: Int32 = -1

    public init(path: String? = nil) throws {
        let resolved = try path ?? Self.findDevicePath()
        let handle = Darwin.open(resolved, O_RDWR | O_NOCTTY | O_NONBLOCK)
        guard handle >= 0 else {
            throw BBError.ioFailure("open(\(resolved)) errno=\(errno)")
        }
        var tio = termios()
        if tcgetattr(handle, &tio) == 0 {
            cfmakeraw(&tio)
            cfsetspeed(&tio, speed_t(B115200))
            tio.c_cflag |= tcflag_t(CLOCAL | CREAD)
            _ = tcsetattr(handle, TCSANOW, &tio)
        }
        _ = ioctl(handle, TIOCEXCL)
        self.devicePath = resolved
        self.fd = handle
    }

    deinit {
        close()
    }

    public static func findDevicePath() throws -> String {
        let fm = FileManager.default
        let entries = (try? fm.contentsOfDirectory(atPath: "/dev")) ?? []
        let bbModems = entries.filter { $0.hasPrefix("cu.usbmodemBB") }.sorted()
        if let first = bbModems.first { return "/dev/\(first)" }
        let anyModems = entries.filter { $0.hasPrefix("cu.usbmodem") }.sorted()
        if let first = anyModems.first { return "/dev/\(first)" }
        throw BBError.noDeviceFound
    }

    public func write(_ data: Data) throws {
        guard fd >= 0 else { throw BBError.ioFailure("Serial fd closed") }
        try data.withUnsafeBytes { rawBuf in
            guard let base = rawBuf.baseAddress?.assumingMemoryBound(to: UInt8.self) else { return }
            var sent = 0
            while sent < data.count {
                let n = Darwin.write(fd, base.advanced(by: sent), data.count - sent)
                if n > 0 {
                    sent += n
                } else if errno == EAGAIN || errno == EINTR {
                    var pfd = pollfd(fd: fd, events: Int16(POLLOUT), revents: 0)
                    _ = Darwin.poll(&pfd, 1, 50)
                } else {
                    throw BBError.ioFailure("write(\(devicePath)) errno=\(errno)")
                }
            }
        }
    }

    public func readAvailable(maxBytes: Int) throws -> Data {
        guard fd >= 0, maxBytes > 0 else { return Data() }
        let cap = min(maxBytes, 65536)
        var buf = Data(count: cap)
        let n = buf.withUnsafeMutableBytes { rawBuf -> Int in
            guard let dst = rawBuf.baseAddress else { return 0 }
            return Darwin.read(fd, dst, cap)
        }
        if n > 0 {
            if n < cap { buf.removeSubrange(n..<cap) }
            return buf
        }
        if n < 0 && errno != EAGAIN && errno != EINTR {
            throw BBError.ioFailure("read(\(devicePath)) errno=\(errno)")
        }
        return Data()
    }

    public func resetRx() {
        if fd >= 0 { _ = tcflush(fd, TCIFLUSH) }
    }

    public func close() {
        if fd >= 0 {
            _ = ioctl(fd, TIOCNXCL)
            Darwin.close(fd)
            fd = -1
        }
    }
}

public enum BBAutoTransport {
    /// Connects to `BurningBridgeUSBDriver.dext` first, falling back to userspace `/dev/cu.usbmodem*`.
    public static func openPreferred(serialPath: String? = nil) throws -> BBTransport {
        if serialPath == nil, let dext = try? BBDextTransport() {
            return dext
        }
        return try BBCDCSerialTransport(path: serialPath)
    }
}
