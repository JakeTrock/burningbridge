import Foundation
import CoreMediaIO

let providerSource = BBCameraProviderSource(clientQueue: nil)
CMIOExtensionProvider.startService(provider: providerSource.provider)
CFRunLoopRun()
