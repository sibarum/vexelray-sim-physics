package dev.vexelray.sim.physics.demo;

import dev.vexelray.gui.core.Gui;
import dev.vexelray.gui.core.Node;
import dev.vexelray.gui.core.input.Trigger;
import dev.vexelray.gui.core.layout.LayoutEnums.AlignItems;
import dev.vexelray.gui.core.layout.LayoutEnums.Direction;
import dev.vexelray.gui.core.layout.LayoutEnums.Justify;
import dev.vexelray.gui.core.layout.Length;
import dev.vexelray.gui.core.style.Role;
import dev.vexelray.gui.icons.Icon;
import dev.vexelray.gui.icons.IconView;
import dev.vexelray.gui.widget.Button;
import dev.vexelray.gui.widget.ChordView;

import java.util.List;

/**
 * The window's controls laid out as a remote's keys, as Rasterware's pad of transforms is: nine keys in three rows, one
 * rounded square cut by narrow grooves.
 *
 * <pre>
 *   ↻ Twirl   ↑ Toss    ⟲ Flip
 *   ← Push    ⏯ Pause   → Push
 *   ≈ Air     ↓ Dunk    ↺ Let go
 * </pre>
 *
 * <p>The arrows are the shoves that go the way they point, as a remote's direction keys; the middle is round, the
 * remote's OK, and pauses; the turns are at the top corners and the two that start something over, air and letting go
 * again, at the bottom ones.
 *
 * <p><b>Every key says its chord</b>, drawn as key caps ({@link ChordView}) under its word, read from the keymap as it
 * is bound when the window is built.
 *
 * <p><b>The shapes are the clip's, not drawn.</b> The keys are square {@link Button}s; the pad clips them to its own
 * corner, so the corner keys are rounded on their outer corner and the edge keys keep their straight sides. The grooves
 * are the pad's own fill showing between them, and a key's hover and held fill are clipped the same way.
 */
final class Remote {

    /** A key's side, the groove between two, and the pad's outer corner. */
    static final float KEY_REM = 3.75f;
    static final float GROOVE_REM = 0.125f;
    static final float ROUND_REM = KEY_REM * 0.55f;
    /** The text the caps stand beside: a cap is {@code 1.5} times it. */
    private static final float CHORD_REM = 0.75f;
    private static final Length ICON = Length.rem(0.875f);
    private static final Length WORD = Length.rem(0.6875f);

    private Remote() {
    }

    /** What a key shows, so the view can change it later: its icon and its word. */
    record Face(IconView icon, Node word) {
    }

    /**
     * {@code b}'s own words replaced by {@code icon}, {@code word} and the first of {@code chords} as caps, stacked
     * and centred in a square key. {@code ink} is what they are drawn in: the button's own ink for its kind.
     */
    static Face key(Gui gui, Button b, Icon icon, String word, List<Trigger> chords, Role ink, Role dim) {
        IconView picture = IconView.of(gui, icon).size(ICON).tint(ink);
        picture.node().hitInert(true);
        Node words = gui.text(word).textSize(WORD).wordWrap(false).textColor(ink).hitInert(true);
        Node chord = chords.isEmpty() ? gui.box().size(Length.ZERO, Length.ZERO)
                : ChordView.of(gui, chords.get(0), CHORD_REM, dim);
        b.node().direction(Direction.COLUMN).justify(Justify.CENTER).alignItems(AlignItems.CENTER)
                .gap(Length.rem(0.05f)).padding(Length.ZERO, Length.ZERO)
                .size(Length.rem(KEY_REM), Length.rem(KEY_REM)).corner(Length.ZERO)
                .arrange(picture.node(), words, chord);
        return new Face(picture, words);
    }

    /** The middle key, round in a cell of the groove's colour, so the keys round it meet it across a groove too. */
    static Node middle(Gui gui, Button b) {
        b.node().corner(Length.rem(KEY_REM / 2f));
        return gui.box().size(Length.rem(KEY_REM), Length.rem(KEY_REM)).scroll(false, false).children(b.node());
    }

    /** Nine keys, row by row, as the pad: clipped to its rounded corner, the grooves its fill. */
    static Node pad(Gui gui, Node... keys) {
        if (keys.length != 9) {
            throw new IllegalArgumentException("a remote's pad has nine keys, not " + keys.length);
        }
        return gui.column().gap(Length.rem(GROOVE_REM))
                .corner(Length.rem(ROUND_REM)).clip(true).background(Role.WELL)
                .border(Length.dp(1f), Role.LINE).scroll(false, false)
                .children(row(gui, keys[0], keys[1], keys[2]), row(gui, keys[3], keys[4], keys[5]),
                        row(gui, keys[6], keys[7], keys[8]));
    }

    private static Node row(Gui gui, Node... cells) {
        return gui.row().gap(Length.rem(GROOVE_REM)).scroll(false, false).children(cells);
    }
}
