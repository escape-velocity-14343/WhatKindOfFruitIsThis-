package ducksim;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.ByteOrder;
import java.util.Locale;

/** Optional native Windows XInput support. Other platforms use keyboard input. */
final class Gamepad implements AutoCloseable {
    private static final ValueLayout.OfShort SHORT = ValueLayout.JAVA_SHORT_UNALIGNED.withOrder(ByteOrder.LITTLE_ENDIAN);
    private final Arena arena;
    private final MethodHandle getState;
    private final MemorySegment state;
    boolean connected;

    Gamepad() {
        Arena opened = null;
        MethodHandle handle = null;
        MemorySegment buffer = null;
        if (System.getProperty("os.name").toLowerCase(Locale.ROOT).startsWith("windows")) {
            for (String library : new String[]{"xinput1_4.dll", "xinput9_1_0.dll"}) {
                Arena attempt = Arena.ofShared();
                try {
                    var address = SymbolLookup.libraryLookup(library, attempt).find("XInputGetState").orElseThrow();
                    handle = Linker.nativeLinker().downcallHandle(address, FunctionDescriptor.of(
                            ValueLayout.JAVA_INT, ValueLayout.JAVA_INT, ValueLayout.ADDRESS));
                    buffer = attempt.allocate(16, 4);
                    opened = attempt;
                    break;
                } catch (RuntimeException ex) {
                    attempt.close();
                }
            }
        }
        arena = opened;
        getState = handle;
        state = buffer;
    }

    Controls poll() {
        connected = false;
        if (getState == null) return Controls.NONE;
        try {
            for (int slot = 0; slot < 4; slot++) {
                if ((int) getState.invokeExact(slot, state) != 0) continue;
                connected = true;
                int buttons = Short.toUnsignedInt(state.get(SHORT, 4));
                return new Controls(axis(state.get(SHORT, 10)), -axis(state.get(SHORT, 8)),
                        -axis(state.get(SHORT, 12)), (buttons & 0x1000) != 0,
                        (buttons & 0x2000) != 0, (buttons & 0x4000) != 0,
                        (buttons & 0x8000) != 0, (buttons & 0x0200) != 0, (buttons & 0x0100) != 0);
            }
        } catch (Throwable ex) {
            connected = false;
        }
        return Controls.NONE;
    }
    private static double axis(short raw) {
        double value = Math.max(-1, raw / 32767.0);
        return Math.copySign(Math.max(0, (Math.abs(value) - .16) / .84), value);
    }
    public void close() { if (arena != null) arena.close(); }
}
