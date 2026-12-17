import Cocoa
import WebKit

final class AppDelegate: NSObject, NSApplicationDelegate {
    private var window: NSWindow!
    private var webView: WKWebView!
    private var statusLabel: NSTextField!
    private var serverProcess: Process?
    private var managedServer = false

    private let dashboardURL = URL(string: "http://127.0.0.1:8765/dashboard")!
    private let statusURL = URL(string: "http://127.0.0.1:8765/api/status")!

    func applicationDidFinishLaunching(_ notification: Notification) {
        buildUI()
        startOrAttachServer()
    }

    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool {
        return true
    }

    func applicationWillTerminate(_ notification: Notification) {
        if managedServer, let proc = serverProcess, proc.isRunning {
            proc.terminate()
            proc.waitUntilExit()
        }
    }

    private func buildUI() {
        let screenFrame = NSScreen.main?.visibleFrame ?? NSRect(x: 0, y: 0, width: 1440, height: 900)
        let w = min(1380.0, screenFrame.width * 0.90)
        let h = min(880.0, screenFrame.height * 0.90)
        let frame = NSRect(
            x: screenFrame.midX - w / 2.0,
            y: screenFrame.midY - h / 2.0,
            width: w,
            height: h
        )

        window = NSWindow(
            contentRect: frame,
            styleMask: [.titled, .closable, .miniaturizable, .resizable],
            backing: .buffered,
            defer: false
        )
        window.title = "ReBot B601-RS 遥操作上位机"
        window.appearance = NSAppearance(named: .darkAqua)
        window.backgroundColor = NSColor(calibratedRed: 0.06, green: 0.09, blue: 0.16, alpha: 1.0)

        let rootView = NSView(frame: NSRect(x: 0, y: 0, width: w, height: h))
        rootView.autoresizingMask = [.width, .height]
        window.contentView = rootView

        let barHeight: CGFloat = 40
        let topBar = NSView(frame: NSRect(x: 0, y: h - barHeight, width: w, height: barHeight))
        topBar.autoresizingMask = [.width, .minYMargin]
        topBar.wantsLayer = true
        topBar.layer?.backgroundColor = NSColor(calibratedRed: 0.09, green: 0.13, blue: 0.22, alpha: 1.0).cgColor
        rootView.addSubview(topBar)

        statusLabel = NSTextField(labelWithString: "正在检查本地上位机服务...")
        statusLabel.frame = NSRect(x: 14, y: 10, width: 520, height: 20)
        statusLabel.font = NSFont.systemFont(ofSize: 12, weight: .medium)
        statusLabel.textColor = NSColor(calibratedWhite: 0.85, alpha: 1.0)
        topBar.addSubview(statusLabel)

        let btnQuest = NSButton(title: "推送到 Quest 3 (ADB)", target: self, action: #selector(openInQuest))
        btnQuest.bezelStyle = .rounded
        btnQuest.frame = NSRect(x: w - 410, y: 6, width: 155, height: 28)
        btnQuest.autoresizingMask = [.minXMargin]
        topBar.addSubview(btnQuest)

        let btnBrowser = NSButton(title: "在浏览器打开", target: self, action: #selector(openInBrowser))
        btnBrowser.bezelStyle = .rounded
        btnBrowser.frame = NSRect(x: w - 245, y: 6, width: 120, height: 28)
        btnBrowser.autoresizingMask = [.minXMargin]
        topBar.addSubview(btnBrowser)

        let btnReload = NSButton(title: "刷新网页", target: self, action: #selector(reloadPage))
        btnReload.bezelStyle = .rounded
        btnReload.frame = NSRect(x: w - 115, y: 6, width: 100, height: 28)
        btnReload.autoresizingMask = [.minXMargin]
        topBar.addSubview(btnReload)

        let config = WKWebViewConfiguration()
        config.preferences.setValue(true, forKey: "developerExtrasEnabled")
        webView = WKWebView(frame: NSRect(x: 0, y: 0, width: w, height: h - barHeight), configuration: config)
        webView.autoresizingMask = [.width, .height]
        webView.setValue(false, forKey: "drawsBackground")
        rootView.addSubview(webView)

        window.makeKeyAndOrderFront(nil)
        NSApp.activate(ignoringOtherApps: true)
    }

    @objc private func reloadPage() {
        if webView.url == nil {
            webView.load(URLRequest(url: dashboardURL))
        } else {
            webView.reload()
        }
    }

    @objc private func openInBrowser() {
        NSWorkspace.shared.open(dashboardURL)
    }

    @objc private func openInQuest() {
        statusLabel.stringValue = "正在连接 Quest 3 (ADB)..."
        DispatchQueue.global(qos: .userInitiated).async {
            let adbCandidates = [
                NSString(string: "~/Library/Android/sdk/platform-tools/adb").expandingTildeInPath,
                "/opt/homebrew/bin/adb",
                "/usr/local/bin/adb",
            ]
            guard let adb = adbCandidates.first(where: { FileManager.default.isExecutableFile(atPath: $0) }) else {
                DispatchQueue.main.async {
                    self.statusLabel.stringValue = "未找到 adb（请安装 Android platform-tools）"
                }
                return
            }
            let rev = Process()
            rev.executableURL = URL(fileURLWithPath: adb)
            rev.arguments = ["reverse", "tcp:8765", "tcp:8765"]
            try? rev.run()
            rev.waitUntilExit()

            let openCmd = Process()
            openCmd.executableURL = URL(fileURLWithPath: adb)
            openCmd.arguments = [
                "shell", "am", "start", "-a", "android.intent.action.VIEW",
                "-d", "http://127.0.0.1:8765/dashboard", "com.oculus.browser",
            ]
            let pipe = Pipe()
            openCmd.standardError = pipe
            try? openCmd.run()
            openCmd.waitUntilExit()

            DispatchQueue.main.async {
                if openCmd.terminationStatus == 0 {
                    self.statusLabel.stringValue = "已在 Quest 3 打开 http://127.0.0.1:8765/dashboard"
                } else {
                    self.statusLabel.stringValue = "Quest 3 未连接（请插好 USB 并开启调试授权）"
                }
            }
        }
    }

    private func isServerHealthy() -> Bool {
        var request = URLRequest(url: statusURL)
        request.timeoutInterval = 0.6
        let sem = DispatchSemaphore(value: 0)
        var ok = false
        URLSession.shared.dataTask(with: request) { _, response, _ in
            if let http = response as? HTTPURLResponse, http.statusCode == 200 {
                ok = true
            }
            sem.signal()
        }.resume()
        sem.wait()
        return ok
    }

    private func findAppDir() -> String? {
        if let res = Bundle.main.resourcePath {
            let bundled = (res as NSString).appendingPathComponent("app")
            if FileManager.default.fileExists(atPath: (bundled as NSString).appendingPathComponent("server.py")) {
                return bundled
            }
        }
        let bundleDir = (Bundle.main.bundlePath as NSString).deletingLastPathComponent
        let parentDir = (bundleDir as NSString).deletingLastPathComponent
        if FileManager.default.fileExists(atPath: (parentDir as NSString).appendingPathComponent("server.py")) {
            return parentDir
        }
        return nil
    }

    private func findPython(appDir: String) -> String? {
        if let envPy = ProcessInfo.processInfo.environment["REBOT_TELEOP_PYTHON"],
           FileManager.default.isExecutableFile(atPath: envPy) {
            return envPy
        }
        let bundleDir = (Bundle.main.bundlePath as NSString).deletingLastPathComponent
        let repoDir = (bundleDir as NSString).deletingLastPathComponent
        let candidates = [
            (repoDir as NSString).appendingPathComponent(".venv/bin/python"),
            (appDir as NSString).appendingPathComponent(".venv/bin/python"),
            NSString(string: "~/.gemini/antigravity/scratch/quest3_pose_reader/.venv/bin/python").expandingTildeInPath,
            NSString(string: "~/.gemini/antigravity/scratch/rebot-quest3-teleop/.venv/bin/python").expandingTildeInPath,
            NSString(string: "~/miniconda3/envs/rebot/bin/python").expandingTildeInPath,
            "/opt/homebrew/bin/python3",
            "/usr/local/bin/python3",
            "/usr/bin/python3",
        ]
        for py in candidates where FileManager.default.isExecutableFile(atPath: py) {
            let probe = Process()
            probe.executableURL = URL(fileURLWithPath: py)
            probe.arguments = ["-c", "import websockets, yaml, numpy, scipy, pin"]
            probe.standardOutput = Pipe()
            probe.standardError = Pipe()
            if (try? probe.run()) != nil {
                probe.waitUntilExit()
                if probe.terminationStatus == 0 {
                    return py
                }
            }
        }
        return candidates.first(where: { FileManager.default.isExecutableFile(atPath: $0) })
    }

    private func startOrAttachServer() {
        DispatchQueue.global(qos: .userInitiated).async {
            if self.isServerHealthy() {
                DispatchQueue.main.async {
                    self.statusLabel.stringValue = "已连接现有服务: http://127.0.0.1:8765/dashboard"
                    self.webView.load(URLRequest(url: self.dashboardURL))
                }
                return
            }

            guard let appDir = self.findAppDir(), let py = self.findPython(appDir: appDir) else {
                DispatchQueue.main.async {
                    self.statusLabel.stringValue = "未找到 Python 环境（请先在仓库目录运行 ./setup.sh）"
                }
                return
            }

            let proc = Process()
            proc.executableURL = URL(fileURLWithPath: py)
            proc.currentDirectoryURL = URL(fileURLWithPath: appDir)
            proc.arguments = [
                (appDir as NSString).appendingPathComponent("server.py"),
                "--robot-model", "b601_rs",
                "--hand", "right",
                "--clutch", "trigger",
                "--v1-forward", "127.0.0.1:63901",
                "--v1-swap-trigger-grip",
            ]
            var env = ProcessInfo.processInfo.environment
            let existingDyld = env["DYLD_LIBRARY_PATH"] ?? ""
            env["DYLD_LIBRARY_PATH"] = existingDyld.isEmpty ? "/usr/local/lib" : "/usr/local/lib:\(existingDyld)"
            proc.environment = env

            do {
                try proc.run()
                self.serverProcess = proc
                self.managedServer = true
            } catch {
                DispatchQueue.main.async {
                    self.statusLabel.stringValue = "启动服务失败: \(error.localizedDescription)"
                }
                return
            }

            let deadline = Date().addingTimeInterval(8.0)
            while Date() < deadline {
                if self.isServerHealthy() {
                    DispatchQueue.main.async {
                        self.statusLabel.stringValue = "服务已就绪: http://127.0.0.1:8765/dashboard"
                        self.webView.load(URLRequest(url: self.dashboardURL))
                    }
                    return
                }
                if !proc.isRunning {
                    break
                }
                Thread.sleep(forTimeInterval: 0.2)
            }

            DispatchQueue.main.async {
                self.statusLabel.stringValue = "服务启动超时，请检查端口 8765/8766 是否被占用"
            }
        }
    }
}

let app = NSApplication.shared
app.setActivationPolicy(.regular)
let delegate = AppDelegate()
app.delegate = delegate
app.run()
