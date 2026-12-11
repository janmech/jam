import AppKit
// Renders the jam logo: the mark (faders) from an SVG plus the "jam" wordmark in Futura Bold.
// Futura's j has a straight descender: the j keeps Futura's dot, stem and hook are drawn here.
//
// Usage (from misc/logo):
//   swiftc -O render_logo.swift -o /tmp/render_logo
//   /tmp/render_logo jam_logo_mark.svg jam_logo_558.png  558  4F7FF2
//   /tmp/render_logo jam_logo_mark.svg jam_logo_1024.png 1024 4F7FF2
//
// 4F7FF2 is the blue of the fader bars in jam_logo_mark.svg
//
// Arguments: <mark svg> <output png> <size in px> [wordmark color as hex, default 111111]
let args = CommandLine.arguments
let size = CGFloat(Double(args[3])!)
let scale = size / 1024
// optional 4th argument: wordmark color as hex (default 111111)
let inkHex = UInt32(args.count > 4 ? args[4] : "111111", radix: 16)!
let ink = NSColor(srgbRed: CGFloat((inkHex >> 16) & 0xFF) / 255, green: CGFloat((inkHex >> 8) & 0xFF) / 255, blue: CGFloat(inkHex & 0xFF) / 255, alpha: 1)
guard let image = NSImage(contentsOf: URL(fileURLWithPath: args[1])) else { print("cannot load \(args[1])"); exit(1) }
let rep = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: Int(size), pixelsHigh: Int(size), bitsPerSample: 8, samplesPerPixel: 4, hasAlpha: true, isPlanar: false, colorSpaceName: .deviceRGB, bytesPerRow: 0, bitsPerPixel: 0)!
NSGraphicsContext.saveGraphicsState()
NSGraphicsContext.current = NSGraphicsContext(bitmapImageRep: rep)
image.draw(in: NSRect(x: 0, y: 0, width: size, height: size))

let font = NSFont(name: "Futura-Bold", size: 300 * scale)!
let kern = -6 * scale
let baselineFromTop: CGFloat = 870
let full = NSAttributedString(string: "jam", attributes: [.font: font, .kern: kern])
let originX = (size - full.size().width) / 2
let baseline = size - baselineFromTop * scale

// "am": the whole word with a transparent j, so the spacing stays Futura's
let word = NSMutableAttributedString(string: "jam", attributes: [.font: font, .foregroundColor: ink, .kern: kern])
word.addAttribute(.foregroundColor, value: NSColor.clear, range: NSRange(location: 0, length: 1))
word.draw(with: NSRect(x: originX, y: baseline, width: size, height: 0), options: [])

// j: only the dot from Futura (clipped above the x-height), stem and hook are drawn below
let unit = font.pointSize / 300                      // glyph outline units at 300 pt
let xHeightY = baseline + 153.9 * unit               // top of Futura's j stem
NSGraphicsContext.saveGraphicsState()
NSRect(x: 0, y: xHeightY + 1, width: size, height: size).clip()
NSAttributedString(string: "j", attributes: [.font: font, .foregroundColor: ink])
    .draw(with: NSRect(x: originX, y: baseline, width: size, height: 0), options: [])
NSGraphicsContext.restoreGraphicsState()

// Stem edges of Futura Bold j: x = 18.6 ... 72.9 (from the glyph outline)
let stemWidth = (72.9 - 18.6) * unit
let stemCenterX = originX + (18.6 + 72.9) / 2 * unit

// Hook below the baseline: down, quarter circle to the left, short tail
let depth = 100 * scale
let radius = depth - stemWidth / 2 - 4 * scale
let arcCenter = NSPoint(x: stemCenterX - radius, y: baseline - depth + stemWidth / 2 + radius)
let hook = NSBezierPath()
hook.move(to: NSPoint(x: stemCenterX, y: xHeightY))
hook.line(to: NSPoint(x: stemCenterX, y: arcCenter.y))
hook.appendArc(withCenter: arcCenter, radius: radius, startAngle: 0, endAngle: -90, clockwise: true)
hook.line(to: NSPoint(x: arcCenter.x - radius * 0.2, y: baseline - depth + stemWidth / 2))
hook.lineWidth = stemWidth
hook.lineCapStyle = .butt
ink.setStroke()
hook.stroke()

NSGraphicsContext.restoreGraphicsState()
try! rep.representation(using: .png, properties: [:])!.write(to: URL(fileURLWithPath: args[2]))
