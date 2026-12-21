import SwiftUI
import SystemExtensions

@MainActor
final class BBAppController: NSObject, ObservableObject, OSSystemExtensionRequestDelegate {
    static let dextBundleID   = "com.burningbridge.driver"
    static let cameraBundleID = "com.burningbridge.camera"

    @Published var extensionStatus: String = "System Extensions idle"
    @Published var transportLabel: String = "Disconnected"
    @Published var deviceStatus: BBDeviceStatus?
    @Published var peerInfo: BBPeerInfo?
    @Published var logMessage: String = "Ready."

    private var session: BBSession?

    func activateExtension(_ identifier: String) {
        extensionStatus = "Requesting activation for \(identifier)…"
        let req = OSSystemExtensionRequest.activationRequest(forExtensionWithIdentifier: identifier, queue: .main)
        req.delegate = self
        OSSystemExtensionManager.shared.submitRequest(req)
    }

    func deactivateExtension(_ identifier: String) {
        extensionStatus = "Requesting deactivation for \(identifier)…"
        let req = OSSystemExtensionRequest.deactivationRequest(forExtensionWithIdentifier: identifier, queue: .main)
        req.delegate = self
        OSSystemExtensionManager.shared.submitRequest(req)
    }

    nonisolated func request(
        _ request: OSSystemExtensionRequest,
        actionForReplacingExtension existing: OSSystemExtensionProperties,
        withExtension ext: OSSystemExtensionProperties
    ) -> OSSystemExtensionRequest.ReplacementAction {
        .replace
    }

    nonisolated func requestNeedsUserApproval(_ request: OSSystemExtensionRequest) {
        Task { @MainActor in
            self.extensionStatus = "Awaiting user approval in System Settings → General → Login Items & Extensions (\(request.identifier))."
        }
    }

    nonisolated func request(_ request: OSSystemExtensionRequest, didFinishWithResult result: OSSystemExtensionRequest.Result) {
        Task { @MainActor in
            switch result {
            case .completed:
                self.extensionStatus = "Activated \(request.identifier)."
            case .willCompleteAfterReboot:
                self.extensionStatus = "\(request.identifier) will finish activating after reboot."
            @unknown default:
                self.extensionStatus = "\(request.identifier) finished (\(result.rawValue))."
            }
        }
    }

    nonisolated func request(_ request: OSSystemExtensionRequest, didFailWithError error: Error) {
        Task { @MainActor in
            self.extensionStatus = "\(request.identifier) error: \(error.localizedDescription)"
        }
    }

    func connectAndProbe() {
        do {
            if session == nil {
                let transport = try BBAutoTransport.openPreferred()
                session = try BBSession(transport: transport)
                transportLabel = transport.transportName
            }
            guard let s = session else { return }
            let st = try s.getStatus()
            deviceStatus = st
            peerInfo = try? s.probePeer()
            logMessage = String(
                format: "Node 0x%04X (%@, %@) • CRC OK %u/%u",
                st.localNodeID,
                st.isRoot ? "Root/CM" : "Leaf",
                st.lastSpeed,
                st.hwCrcOk,
                st.hwPackets
            )
        } catch {
            disconnect()
            logMessage = error.localizedDescription
        }
    }

    func disconnect() {
        session?.close()
        session = nil
        transportLabel = "Disconnected"
        deviceStatus = nil
        peerInfo = nil
    }

    func sendVTR(_ cmd: BBAVCVTRCommand) {
        do {
            if session == nil { connectAndProbe() }
            guard let s = session else { return }
            let resp = try s.sendAVCVTR(cmd)
            let hex = resp.map { String(format: "%02X", $0) }.joined(separator: " ")
            logMessage = "AV/C \(cmd.rawValue) → [\(hex)]"
        } catch {
            logMessage = "AV/C \(cmd.rawValue) failed: \(error.localizedDescription)"
        }
    }

    func toggleCMP(start: Bool) {
        do {
            if session == nil { connectAndProbe() }
            guard let s = session else { return }
            if start {
                try s.startCMPStream()
                logMessage = "Started IEC 61883-1 CMP oPCR0 stream."
            } else {
                try s.stopCMPStream()
                logMessage = "Stopped IEC 61883-1 CMP oPCR0 stream."
            }
            peerInfo = try? s.probePeer()
        } catch {
            logMessage = error.localizedDescription
        }
    }
}

struct BurningBridgeRootView: View {
    @StateObject private var ctrl = BBAppController()

    var body: some View {
        VStack(alignment: .leading, spacing: 14) {
            HStack {
                VStack(alignment: .leading, spacing: 2) {
                    Text("BurningBridge FireWire 400")
                        .font(.title2.bold())
                    Text("USBDriverKit + CoreMediaIO HDV/DV Camera & AV/C Deck Utility")
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }
                Spacer()
                Text(ctrl.transportLabel)
                    .font(.caption.monospaced())
                    .padding(.horizontal, 8)
                    .padding(.vertical, 4)
                    .background(Color.secondary.opacity(0.15))
                    .clipShape(RoundedRectangle(cornerRadius: 6))
            }

            GroupBox("1. macOS System Extensions") {
                VStack(alignment: .leading, spacing: 8) {
                    HStack(spacing: 8) {
                        Button("Install CoreMediaIO Camera") {
                            ctrl.activateExtension(BBAppController.cameraBundleID)
                        }
                        Button("Install USBDriverKit .dext") {
                            ctrl.activateExtension(BBAppController.dextBundleID)
                        }
                        Spacer()
                        Button("Uninstall Camera") {
                            ctrl.deactivateExtension(BBAppController.cameraBundleID)
                        }
                        Button("Uninstall .dext") {
                            ctrl.deactivateExtension(BBAppController.dextBundleID)
                        }
                    }
                    Text(ctrl.extensionStatus)
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }
                .padding(4)
            }

            GroupBox("2. IEEE 1394a Bus & Peer Camcorder") {
                VStack(alignment: .leading, spacing: 8) {
                    HStack {
                        Button("Probe Bus") { ctrl.connectAndProbe() }
                        Button("Start CMP oPCR0") { ctrl.toggleCMP(start: true) }
                        Button("Stop CMP oPCR0") { ctrl.toggleCMP(start: false) }
                        Spacer()
                        Button("Release Port") { ctrl.disconnect() }
                    }
                    if let st = ctrl.deviceStatus {
                        Text(
                            String(
                                format: "Local: 0x%04X  Root: %@  CM_Sent: %u  PeerActive: %@  HW_CRC: %u/%u",
                                st.localNodeID,
                                st.isRoot ? "Yes" : "No",
                                st.cmSent,
                                st.peerActive ? "Yes" : "No",
                                st.hwCrcOk,
                                st.hwPackets
                            )
                        )
                        .font(.caption.monospaced())
                    }
                    if let peer = ctrl.peerInfo {
                        Text(
                            String(
                                format: "Peer: 0x%04X  GUID: 0x%016llX  oPCR0: 0x%08X",
                                peer.nodeID, peer.guid, peer.oPCR0
                            )
                        )
                        .font(.caption.monospaced())
                    }
                }
                .padding(4)
            }

            GroupBox("3. AV/C VTR Tape Transport") {
                HStack(spacing: 10) {
                    ForEach(BBAVCVTRCommand.allCases, id: \.rawValue) { cmd in
                        Button(cmd.rawValue) { ctrl.sendVTR(cmd) }
                    }
                }
                .padding(4)
            }

            Text(ctrl.logMessage)
                .font(.caption.monospaced())
                .foregroundStyle(.secondary)
                .lineLimit(2)
        }
        .padding(16)
        .frame(minWidth: 580, minHeight: 340)
    }
}

@main
struct BurningBridgeHostApp: App {
    var body: some Scene {
        WindowGroup {
            BurningBridgeRootView()
        }
        .windowResizability(.contentSize)
    }
}
