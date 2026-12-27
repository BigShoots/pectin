# Displays

## Underscan

Some TVs cut off the edges of an HDMI picture. If macOS expects this from your TV, **System Settings → Displays** shows an **Underscan** slider that shrinks the desktop until the menu bar and the Dock are visible. macOS remembers the setting for each display. The HDMI signal stays the same and the display hardware does the scaling.

pectin uses the same rule as macOS to decide when the slider appears, based on what the display reports in its EDID.

| Display | Slider |
| --- | --- |
| Reports an HDMI (CTA-861) extension without further details | Shown |
| The same, but says that it does not crop computer formats | Shown for TV formats such as 1080p and 4K only |
| States for each kind of format whether it crops the picture | Shown where it always crops |
| Reports no such extension, or no EDID | Hidden |

The slider can also appear for computer monitors that crop nothing. Macs do the same. It starts at full size, so nothing changes until you move it.

The desktop can be scaled down to half its size. Modes that already need more than that at the chosen setting stay at full size.

### Design

`IOAVFamily` on a Mac reads this information from the EDID. pectin creates the timings itself, so [overscan.hpp](../drivers/display/overscan.hpp) applies the same rule. Project Malum marks every timing as overscanned instead. That also covers TVs that crop without saying so, but it makes a claim for displays that state the opposite. pectin has no setting to force the slider.

Cam396's [underscan support in Project Malum](https://github.com/Cam396/ProjectMalum/blob/1c006ec/docs/OVERSCAN.md) showed which timing field controls the slider and that the swap request carries the smaller rectangle. The implementation here is independent.

## Night Shift

macOS gives each display a color matrix, and Pectin applies it as macOS defines it: to red, green and blue together and in linear light. The pointer gets the same colors. Screenshots do not, as on a Mac.

### Design

WindowServer sends the matrix through `IOMobileFramebufferSetMatrix`. A Mac's display hardware applies it. The Pi's display controller has a matrix as well, but nothing before it that turns the sRGB signal into linear light, so mixed colors would come out wrong. Scaling the three channels alone would be simpler and just as wrong. The matrix is therefore part of the conversion that the GPU does for the display:

- **Desktop.** The picture that macOS drew stays as it is. Only its copy for the display is decoded, multiplied, clipped to the display's range and encoded again, in sRGB or in HDR10. On an HDR10 display the matrix applies to BT.2020 light. Without a tint, every picture takes the same fast way as before.
- **Pointer.** The driver converts its bitmap whenever the matrix changes.
- **Fades.** macOS changes the matrix in many small steps and redraws nothing, so a still desktop would keep its old color. A thread of `PectinMetal` in WindowServer sleeps in the kernel until the picture on a display has another matrix than it should have. It then converts that picture again, and the driver shows it without a swap. It waits 10 ms first, because macOS often draws by itself. Pictures that macOS draws or has prepared go first. A slow GPU skips steps, but the last one always arrives. The thread has its own connection to the driver, because macOS locks a connection during a call: on the one that draws, the long sleep would block the next buffer and freeze the screen. The driver refuses to sleep there.

[tint.hpp](../drivers/display/tint.hpp) holds the rules for this. A matrix with an entry beyond ±16 is refused, and one of only zeros changes nothing.

The tint costs GPU time for each picture, because tiles can no longer be copied without a shader. Two mirrored displays share one conversion if their matrices are equal. If they differ, the second one gets its colors a moment later.

**Color Filters** in the Accessibility settings use another call and have no effect yet.
