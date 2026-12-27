package ducksim;

import static ducksim.ArenaView.*;
import java.awt.*;
import java.awt.event.*;
import java.io.IOException;
import java.net.URI;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;
import java.util.concurrent.ConcurrentLinkedQueue;
import javax.swing.*;
import javax.swing.border.EmptyBorder;
import javax.swing.filechooser.FileNameExtensionFilter;
import javax.swing.plaf.basic.BasicComboBoxUI;
import javax.swing.plaf.basic.BasicSplitPaneUI;
import javax.swing.plaf.basic.BasicTabbedPaneUI;
import javax.swing.plaf.basic.BasicToggleButtonUI;

public final class App {
    private static final Set<Integer> DRIVE_KEYS = Set.of(KeyEvent.VK_W, KeyEvent.VK_A, KeyEvent.VK_S,
            KeyEvent.VK_D, KeyEvent.VK_Q, KeyEvent.VK_E, KeyEvent.VK_SPACE, KeyEvent.VK_F,
            KeyEvent.VK_G, KeyEvent.VK_X, KeyEvent.VK_H, KeyEvent.VK_R);
    private final JFrame window = new JFrame("DuckSim | Escape Velocity");
    private final ArenaView arena = new ArenaView();
    private final Arena3D arena3d = new Arena3D();
    private final CardLayout viewLayout = new CardLayout();
    private final JPanel views = new JPanel(viewLayout);
    private final JToggleButton view3d = new JToggleButton("3D", true);
    private final JMenuItem loadCad = new JMenuItem("Import robot STL or OBJ…");
    private final JMenuItem clearCad = new JMenuItem("Use default robot");
    private final JLabel cadModel = label("Default robot model", 12, MUTED);
    private final JTextArea editor = textArea(14), console = textArea(12), telemetry = textArea(12);
    private final Gamepad gamepad = new Gamepad();
    private final Set<Integer> keys = new HashSet<>();
    private final ConcurrentLinkedQueue<String> messages = new ConcurrentLinkedQueue<>();
    private final JComboBox<String> mode = new JComboBox<>(new String[]{"Autonomous", "TeleOp", "Full match"});
    private record AutoChoice(Path manifest, String name) {
        @Override public String toString() { return name; }
    }
    private final JComboBox<AutoChoice> auto = new JComboBox<>();
    private final JComboBox<String> alliance = new JComboBox<>(new String[]{"Red", "Blue"});
    private final JSpinner cadence = new JSpinner(new SpinnerNumberModel(20, 5, 100, 1));
    private final JSpinner jitter = new JSpinner(new SpinnerNumberModel(2, 0, 25, 1));
    private final JSpinner latency = new JSpinner(new SpinnerNumberModel(2.0, 0.0, 25.0, .5));
    private final JLabel scoreRed = label("0", 20, RED), scoreBlue = label("0", 20, BLUE);
    private final JLabel time = label("0:30", 21, TEXT), phase = label("AUTO", 11, MUTED);
    private final JLabel status = label("Ready", 12, GREEN), controller = label("Keyboard", 12, MUTED);
    private final JButton pause = button("Pause"), step = button("Step"), stop = button("Stop");
    private final JTabbedPane tabs = new JTabbedPane();
    private final String example;
    private RunSession session;
    private Path sourcePath;
    private Path projectManifest;
    private final JLabel sourceLabel = label("Built-in example", 12, MUTED);
    private final JMenuItem save = new JMenuItem("Save Java…");
    private Controls lastPad = Controls.NONE;

    public static void main(String[] args) throws Exception {
        if (args.length > 0 && (args[0].equals("--worker") || args[0].equals("--benchmark-worker"))) {
            Worker.run(args);
            return;
        }
        if (args.length > 0 && args[0].equals("--benchmark")) {
            Benchmark.run(args);
            return;
        }
        SwingUtilities.invokeLater(() -> {
            try {
                App app = new App();
                app.show();
                for (int i = 0; i + 1 < args.length; i++) {
                    if (args[i].equals("--robot-mm")) {
                        app.loadMesh(Path.of(args[i + 1]), RobotMesh.Units.MM, 0, false);
                        break;
                    }
                }
                if (args.length >= 2 && args[0].equals("--project")) {
                    app.loadProject(Path.of(args[1]));
                    if (args.length >= 3 && args[2].equals("--run-teleop") && app.projectManifest != null) {
                        app.mode.setSelectedIndex(Mode.TELEOP.ordinal());
                        app.start();
                    }
                    if (args.length >= 3 && args[2].equals("--run-auto") && app.projectManifest != null) {
                        app.mode.setSelectedIndex(Mode.AUTO.ordinal());
                        app.start();
                    }
                }
            }
            catch (IOException ex) { JOptionPane.showMessageDialog(null, ex.toString(), "DuckSim", JOptionPane.ERROR_MESSAGE); }
        });
    }

    private App() throws IOException {
        try (var in = App.class.getResourceAsStream("/RobotCode.java")) {
            if (in == null) throw new IOException("The bundled Java example is missing.");
            example = new String(in.readAllBytes(), StandardCharsets.UTF_8);
        }
        configureTheme();
        styleCombo(mode);
        styleCombo(auto);
        auto.setVisible(false);
        auto.getAccessibleContext().setAccessibleName("Autonomous routine");
        auto.setToolTipText("Autonomous routine for the next run");
        auto.addActionListener(e -> selectAuto());
        styleCombo(alliance);
        alliance.getAccessibleContext().setAccessibleName("Alliance");
        mode.getAccessibleContext().setAccessibleName("Run mode");
        tabs.setUI(new WorkbenchTabs());
        tabs.setOpaque(true);
        tabs.setBackground(BG);
        tabs.setFont(new Font(Font.SANS_SERIF, Font.BOLD, 12));
        view3d.setUI(new BasicToggleButtonUI());
        view3d.setToolTipText("Switch between 3D and overhead");
        view3d.setFocusPainted(false);
        view3d.setBorder(new EmptyBorder(4, 9, 4, 9));
        view3d.setForeground(TEXT);
        view3d.setBackground(PANEL);
        step.setVisible(false);
        step.setToolTipText("Advance 5 ms");
        editor.setText(example);
        editor.setTabSize(4);
        editor.setCaretPosition(0);
        console.setEditable(false);
        telemetry.setEditable(false);
        window.setDefaultCloseOperation(WindowConstants.DISPOSE_ON_CLOSE);
        window.addWindowListener(new WindowAdapter() {
            @Override public void windowDeactivated(WindowEvent e) { keys.clear(); }
            @Override public void windowClosed(WindowEvent e) {
                timer.stop();
                if (session != null) session.close("Stopped");
                gamepad.close();
            }
        });
        Rectangle desktop = GraphicsEnvironment.getLocalGraphicsEnvironment().getMaximumWindowBounds();
        window.setMinimumSize(new Dimension(Math.min(860, desktop.width), Math.min(540, desktop.height)));
        window.setSize(Math.min(1320, desktop.width - 12), Math.min(850, desktop.height - 10));
        window.setLocationRelativeTo(null);
        window.setContentPane(content());
        var menu = new JMenuBar();
        var field = new JMenu("Resources");
        field.add(menuItem("Official BIOBUZZ CAD", "https://cad.onshape.com/documents/a355e772e3d24813de7852ee/w/f106353168f1f92100b81259/e/95d1e1e442b4138cccaf2d73"));
        field.add(menuItem("BIOBUZZ Competition Manual", "https://ftc-resources.firstinspires.org/ftc/game/manual"));
        field.add(menuItem("Pedro Pathing docs", "https://pedropathing.com/docs"));
        menu.add(field);
        var robot = new JMenu("Robot CAD");
        loadCad.addActionListener(e -> importCad());
        clearCad.setEnabled(false);
        clearCad.addActionListener(e -> setMesh(null));
        robot.add(loadCad);
        robot.add(clearCad);
        menu.add(robot);
        window.setJMenuBar(menu);
        var inputMap = window.getRootPane().getInputMap(JComponent.WHEN_IN_FOCUSED_WINDOW);
        inputMap.put(KeyStroke.getKeyStroke(KeyEvent.VK_ENTER, InputEvent.CTRL_DOWN_MASK), "build-run");
        inputMap.put(KeyStroke.getKeyStroke(KeyEvent.VK_S, InputEvent.CTRL_DOWN_MASK), "save-source");
        window.getRootPane().getActionMap().put("build-run", new AbstractAction() {
            @Override public void actionPerformed(ActionEvent event) { start(); }
        });
        window.getRootPane().getActionMap().put("save-source", new AbstractAction() {
            @Override public void actionPerformed(ActionEvent event) { saveSource(); }
        });
        KeyboardFocusManager.getCurrentKeyboardFocusManager().addKeyEventDispatcher(e -> {
            if (!window.isActive()) return false;
            if (e.getID() == KeyEvent.KEY_RELEASED) keys.remove(e.getKeyCode());
            if (e.getID() == KeyEvent.KEY_PRESSED && e.getKeyCode() == KeyEvent.VK_ESCAPE && session != null) {
                session.close("Stopped");
                return true;
            }
            Component focus = KeyboardFocusManager.getCurrentKeyboardFocusManager().getFocusOwner();
            if (e.getID() == KeyEvent.KEY_PRESSED && DRIVE_KEYS.contains(e.getKeyCode()) &&
                    !e.isControlDown() && !e.isAltDown() && !(focus instanceof JTextField) &&
                    !(focus instanceof JTextArea area && area.isEditable()) && session != null &&
                    session.frame != null && session.frame.phase() == Phase.TELEOP && !session.closed) {
                keys.add(e.getKeyCode());
                return true;
            }
            return false;
        });
        window.setIconImage(icon());
        resetPreview();
    }

    private final javax.swing.Timer timer = new javax.swing.Timer(33, e -> tick());
    private void show() {
        window.setVisible(true);
        timer.start();
    }

    private JPanel content() {
        var root = new JPanel(new BorderLayout(8, 8));
        root.setBackground(BG);
        root.setBorder(new EmptyBorder(8, 10, 8, 10));
        var header = new JPanel(new BorderLayout());
        header.setOpaque(false);
        var name = new JPanel(new FlowLayout(FlowLayout.LEFT, 10, 1));
        name.setOpaque(false);
        name.add(new JLabel(new ImageIcon(icon().getScaledInstance(30, 30, Image.SCALE_SMOOTH))));
        name.add(label("DuckSim", 20, TEXT));
        header.add(name, BorderLayout.WEST);
        var command = new JPanel(new FlowLayout(FlowLayout.RIGHT, 6, 0));
        command.setOpaque(false);
        command.add(mode);
        command.add(auto);
        command.add(alliance);
        JButton run = button("Run");
        run.setBackground(YELLOW);
        run.setForeground(BG);
        run.addActionListener(e -> start());
        command.add(run);
        pause.addActionListener(e -> togglePause());
        step.addActionListener(e -> { if (session != null) session.step = true; });
        stop.addActionListener(e -> { if (session != null) session.close("Stopped"); });
        command.add(pause);
        command.add(step);
        command.add(stop);
        JButton reset = button("Reset");
        reset.addActionListener(e -> resetPreview());
        command.add(reset);
        header.add(command, BorderLayout.EAST);
        root.add(header, BorderLayout.NORTH);

        var left = card(new BorderLayout());
        var scoreboard = card(new BorderLayout());
        scoreboard.setBorder(new EmptyBorder(2, 9, 2, 9));
        var clock = new JPanel(new FlowLayout(FlowLayout.CENTER, 13, 2));
        clock.setOpaque(false);
        String scoreHint = "Live score estimate, including pieces already staged in the hive and garden";
        scoreRed.setToolTipText(scoreHint);
        scoreBlue.setToolTipText(scoreHint);
        clock.add(label("RED", 11, RED));
        clock.add(scoreRed);
        clock.add(time);
        clock.add(scoreBlue);
        clock.add(label("BLUE", 11, BLUE));
        scoreboard.add(phase, BorderLayout.WEST);
        scoreboard.add(clock, BorderLayout.CENTER);
        var viewTools = new JPanel(new FlowLayout(FlowLayout.RIGHT, 8, 1));
        viewTools.setOpaque(false);
        scoreboard.add(viewTools, BorderLayout.EAST);
        left.add(scoreboard, BorderLayout.NORTH);
        views.add(arena, "2d");
        views.add(arena3d, "3d");
        left.add(views, BorderLayout.CENTER);
        var route = new JCheckBox("Path", true);
        route.addActionListener(e -> {
            arena.showRoute = arena3d.showRoute = route.isSelected();
            views.repaint();
        });
        viewTools.add(route);
        var trail = new JCheckBox("Trail", true);
        trail.addActionListener(e -> {
            arena.showTrail = arena3d.showTrail = trail.isSelected();
            views.repaint();
        });
        viewTools.add(trail);
        view3d.addActionListener(e -> refreshView());
        viewTools.add(view3d);

        var code = card(new BorderLayout(0, 6));
        var files = new JPanel(new FlowLayout(FlowLayout.LEFT, 5, 5));
        files.setOpaque(false);
        JButton project = button("Open project…"), more = button("Java ▾");
        JMenuItem open = new JMenuItem("Open Java…"), demo = new JMenuItem("Load example");
        var editorActions = new JPopupMenu();
        editorActions.add(open);
        editorActions.add(save);
        editorActions.add(demo);
        more.addActionListener(e -> editorActions.show(more, 0, more.getHeight()));
        project.addActionListener(e -> openProject());
        open.addActionListener(e -> openSource());
        save.addActionListener(e -> saveSource());
        demo.addActionListener(e -> {
            if (replaceSource()) {
                selectSource(null, null, example);
            }
        });
        files.add(project);
        files.add(more);
        var sourceBar = card(new BorderLayout());
        sourceBar.add(files, BorderLayout.NORTH);
        sourceLabel.setBorder(new EmptyBorder(0, 9, 4, 9));
        sourceBar.add(sourceLabel, BorderLayout.SOUTH);
        code.add(sourceBar, BorderLayout.NORTH);
        code.add(scroll(editor), BorderLayout.CENTER);
        var data = card(new BorderLayout());
        data.add(scroll(telemetry));
        tabs.addTab("Telemetry", data);
        tabs.addTab("Code", code);
        tabs.addTab("Console", scroll(console));
        tabs.addTab("Settings", scroll(settings()));

        tabs.setMinimumSize(new Dimension(302, 100));
        var split = new JSplitPane(JSplitPane.HORIZONTAL_SPLIT, left, tabs);
        split.setResizeWeight(1);
        split.setDividerSize(6);
        split.setBorder(null);
        split.setBackground(BG);
        if (split.getUI() instanceof BasicSplitPaneUI ui) {
            ui.getDivider().setBackground(BG);
            ui.getDivider().setBorder(null);
        }
        split.setDividerLocation(window.getWidth() - 329);
        root.add(split, BorderLayout.CENTER);
        var footer = new JPanel(new BorderLayout());
        footer.setOpaque(false);
        footer.add(status, BorderLayout.WEST);
        footer.add(controller, BorderLayout.EAST);
        status.setBorder(new EmptyBorder(0, 0, 0, 24));
        root.add(footer, BorderLayout.SOUTH);
        mode.addActionListener(e -> { if (canPreview()) resetPreview(); });
        alliance.addActionListener(e -> { if (canPreview()) resetPreview(); });
        return root;
    }

    private JPanel settings() {
        var panel = card(new GridBagLayout());
        var c = new GridBagConstraints();
        c.anchor = GridBagConstraints.NORTHWEST;
        c.insets = new Insets(8, 12, 8, 12);
        c.gridx = 0; c.gridy = 0; c.gridwidth = 2;
        panel.add(label("Control Hub timing", 18, TEXT), c);
        c.gridwidth = 1;
        Object[][] settings = {{"Target loop (ms)", cadence}, {"Loop jitter ± (ms)", jitter},
                {"Hub transaction (ms)", latency}};
        for (Object[] row : settings) {
            c.gridy++; c.gridx = 0; panel.add(label((String) row[0], 13, TEXT), c);
            c.gridx = 1; panel.add((Component) row[1], c);
        }
        c.gridy++; c.gridx = 0; c.gridwidth = 2;
        panel.add(label("Timing changes apply on the next run.", 12, MUTED), c);
        c.gridy++;
        panel.add(label("Windows gamepad", 18, TEXT), c);
        c.gridy++;
        panel.add(label("<html>Left stick move · Right stick turn<br>A intake · B launch · X flower · Y drop · RB feed</html>", 13, MUTED), c);
        c.gridy++;
        panel.add(label("<html>WASD drive · QE turn · Space intake<br>Hold R / LB to lower the flower ramp<br>F launch · G flower · X drop · H feed<br>Esc stop</html>", 12, MUTED), c);
        c.gridy++;
        panel.add(cadModel, c);
        c.gridy++; c.weighty = 1; c.weightx = 1;
        panel.add(Box.createGlue(), c);
        return panel;
    }

    private void start() {
        try { cadence.commitEdit(); jitter.commitEdit(); latency.commitEdit(); }
        catch (java.text.ParseException ex) { status.setText("Enter a valid hub timing value"); return; }
        if (session != null) session.close("Rebuilding");
        keys.clear();
        console.setText("");
        messages.clear();
        var settings = new RunSession.Settings(Mode.values()[mode.getSelectedIndex()], alliance.getSelectedIndex(),
                (int) cadence.getValue(), (int) jitter.getValue(), ((Number) latency.getValue()).doubleValue());
        if (projectManifest != null) {
            try {
                SourceProject project = SourceProject.open(projectManifest);
                selectSource(project.manifest(), project.entryFile(), Files.readString(project.entryFile()));
            } catch (IOException ex) {
                status.setText("Project could not be read");
                console.append(ex.getMessage() + "\n");
                tabs.setSelectedIndex(2);
                return;
            }
        }
        session = new RunSession(editor.getText(), projectManifest, settings, message -> {
            if (messages.size() < 200) messages.offer(message);
        });
        tabs.setSelectedIndex(0);
        refreshView();
        var activeView = arena3d.isVisible() ? arena3d : arena;
        activeView.setFocusable(true);
        activeView.requestFocusInWindow();
        Thread.ofVirtual().start(session);
    }
    private void togglePause() {
        if (session != null && session.status.equals("Running")) session.paused = !session.paused;
    }
    private void resetPreview() {
        if (session != null) session.close("Reset");
        session = null;
        refreshView();
        var world = new World(Mode.values()[mode.getSelectedIndex()], alliance.getSelectedIndex(), 20, 2, 2);
        display(Frame.from(world));
        status.setText("Ready");
    }
    private void tick() {
        lastPad = gamepad.poll();
        controller.setText(gamepad.connected ? "Gamepad connected" : "Keyboard · controls in Settings");
        for (int i = 0; i < 40; i++) {
            String line = messages.poll();
            if (line == null) break;
            if (console.getDocument().getLength() > 24_000) console.replaceRange("", 0, 4_000);
            console.append(line + "\n");
        }
        boolean running = session != null && session.status.equals("Running");
        boolean active = session != null && !session.closed && (running || session.frame == null);
        if (active && System.nanoTime() - session.heartbeat > 6_000_000_000L) {
            session.close("Program timed out");
            console.append("Worker stopped after six seconds without a response. Check for a blocking callback.\n");
        }
        if (session != null) {
            session.input = window.isActive() ? controls() : Controls.NONE;
            if (session.frame != null) display(session.frame);
            status.setText(running && session.paused ? "Paused" : session.status);
            if ((session.status.contains("failed") || session.status.contains("error")
                    || session.status.contains("timed out")) && session != errorShown) {
                errorShown = session;
                tabs.setSelectedIndex(2);
            }
        }
        pause.setEnabled(running);
        step.setVisible(running && session.paused);
        step.setEnabled(running && session.paused);
        stop.setEnabled(active);
        pause.setText(running && session.paused ? "Resume" : "Pause");
    }
    private RunSession errorShown;
    private Controls controls() {
        double f = axis(KeyEvent.VK_W, KeyEvent.VK_S);
        double s = axis(KeyEvent.VK_A, KeyEvent.VK_D);
        double t = axis(KeyEvent.VK_Q, KeyEvent.VK_E);
        return new Controls(f == 0 ? lastPad.forward() : f, s == 0 ? lastPad.left() : s,
                t == 0 ? lastPad.turn() : t, keys.contains(KeyEvent.VK_SPACE) || lastPad.intake(),
                keys.contains(KeyEvent.VK_F) || lastPad.launch(), keys.contains(KeyEvent.VK_G) || lastPad.place(),
                keys.contains(KeyEvent.VK_X) || lastPad.drop(), keys.contains(KeyEvent.VK_H) || lastPad.feed(),
                keys.contains(KeyEvent.VK_R) || lastPad.lowerRamp());
    }
    private int axis(int positive, int negative) {
        return (keys.contains(positive) ? 1 : 0) - (keys.contains(negative) ? 1 : 0);
    }

    private void display(Frame frame) {
        if (arena.frame == frame) return;
        arena.frame = frame;
        arena3d.frame = frame;
        if (arena3d.isVisible()) arena3d.repaint();
        else arena.repaint();
        scoreRed.setText(Integer.toString(frame.red()));
        scoreBlue.setText(Integer.toString(frame.blue()));
        int left = (int) Math.ceil(Math.max(0, frame.remaining() - 1e-8));
        time.setText(String.format("%d:%02d", left / 60, left % 60));
        phase.setText(switch (frame.phase()) {
            case AUTO -> "AUTO"; case TRANSITION -> "CHANGEOVER";
            case TELEOP -> "TELEOP"; case FINISHED -> "FINISHED";
        });
        var data = new StringBuilder(String.format(Locale.ROOT,
                "Pose       %6.2f, %6.2f in  %5.1f°\nSpeed      %6.2f in/s\n\n" +
                "Hub loop   %6.2f ms\nBus / CPU  %6.2f / %.2f ms\nBattery    %6.2f V\n" +
                "Encoders   %d / %d / %d / %d\n\n" +
                "Carried    %d\nHive tips  %d red / %d blue\nContacts   %d\nRamp        %.0f%% down\nFlower lift %.1f in\nTurret yaw  %+.1f°\n",
                frame.pose().x(), frame.pose().y(), Math.toDegrees(Math.IEEEremainder(frame.pose().heading(), 2 * Math.PI)),
                frame.speed(), frame.loopMs(), frame.ioMs(), frame.callbackMs(), frame.voltage(),
                frame.encoders()[0], frame.encoders()[1], frame.encoders()[2], frame.encoders()[3],
                frame.inventory(), frame.tips()[0], frame.tips()[1], frame.impacts(),
                frame.rampProgress() * 100, frame.flowerLift(),
                Math.toDegrees(frame.turretYaw())));
        if (!frame.telemetry().isEmpty()) data.append("\nPROGRAM\n");
        frame.telemetry().forEach((key, value) -> data.append("  ").append(key).append("  ").append(value).append('\n'));
        telemetry.setText(data.toString());
    }

    private boolean replaceSource() {
        if (projectManifest != null) return true;
        try {
            String original = sourcePath == null ? example : Files.readString(sourcePath);
            if (editor.getText().equals(original)) return true;
        } catch (IOException ignored) {
            // The previous source is gone. Preserve any edits unless the user confirms.
        }
        return JOptionPane.showConfirmDialog(window, "Discard unsaved Java edits?", "Replace source",
                JOptionPane.YES_NO_OPTION) == JOptionPane.YES_OPTION;
    }
    private void openProject() {
        if (!replaceSource()) return;
        var picker = new JFileChooser();
        picker.setFileSelectionMode(JFileChooser.FILES_AND_DIRECTORIES);
        picker.setFileFilter(new FileNameExtensionFilter("DuckSim project (ducksim.properties)", "properties"));
        if (projectManifest != null) picker.setSelectedFile(projectManifest.toFile());
        if (picker.showOpenDialog(window) != JFileChooser.APPROVE_OPTION) return;
        loadProject(picker.getSelectedFile().toPath());
    }
    private void loadProject(Path selected) {
        if (Files.isDirectory(selected)) selected = selected.resolve(SourceProject.MANIFEST);
        try {
            SourceProject project = SourceProject.open(selected);
            selectSource(project.manifest(), project.entryFile(), Files.readString(project.entryFile()));
            var options = new DefaultComboBoxModel<AutoChoice>();
            for (SourceProject alternative : SourceProject.alternatives(project)) {
                var choice = new AutoChoice(alternative.manifest(), World.limit(alternative.name(), 25));
                options.addElement(choice);
                if (alternative.manifest().equals(project.manifest())) options.setSelectedItem(choice);
            }
            auto.setModel(options);
            auto.setVisible(options.getSize() > 1);
            tabs.setSelectedIndex(1);
        } catch (IOException ex) { showError(ex); }
    }
    private void selectAuto() {
        if (!(auto.getSelectedItem() instanceof AutoChoice choice) || choice.manifest().equals(projectManifest)) return;
        try {
            SourceProject project = SourceProject.open(choice.manifest());
            selectSource(project.manifest(), project.entryFile(), Files.readString(project.entryFile()));
        } catch (IOException ex) {
            for (int i = 0; i < auto.getItemCount(); i++) {
                if (auto.getItemAt(i).manifest().equals(projectManifest)) {
                    auto.setSelectedIndex(i);
                    break;
                }
            }
            showError(ex);
        }
    }
    private void selectSource(Path manifest, Path file, String contents) {
        projectManifest = manifest;
        if (manifest == null) {
            auto.setVisible(false);
            auto.setModel(new DefaultComboBoxModel<>());
        }
        sourcePath = file;
        editor.setText(contents);
        editor.setCaretPosition(0);
        editor.setEditable(manifest == null);
        save.setEnabled(manifest == null);
        sourceLabel.setText(manifest != null ? World.limit(manifest.getParent().getFileName().toString(), 32) + " · on disk"
                : file == null ? "Built-in example" : World.limit(file.getFileName().toString(), 40));
        sourceLabel.setToolTipText(manifest == null ? null : manifest.toString());
    }
    private boolean canPreview() {
        return session == null || session.closed || (session.frame != null && session.frame.phase() == Phase.FINISHED)
                || session.status.contains("failed") || session.status.contains("error");
    }
    private void refreshView() {
        Mode viewedMode = session == null ? Mode.values()[mode.getSelectedIndex()] : session.settings.mode();
        boolean autonomous = viewedMode == Mode.AUTO;
        view3d.setVisible(autonomous);
        controller.setVisible(!autonomous);
        view3d.setText(view3d.isSelected() ? "3D" : "2D");
        view3d.setBackground(view3d.isSelected() ? YELLOW : PANEL);
        view3d.setForeground(view3d.isSelected() ? BG : TEXT);
        viewLayout.show(views, autonomous && view3d.isSelected() ? "3d" : "2d");
    }
    private void importCad() {
        var file = new JFileChooser();
        file.setFileFilter(new FileNameExtensionFilter("Robot meshes (*.stl, *.obj)", "stl", "obj"));
        if (file.showOpenDialog(window) != JFileChooser.APPROVE_OPTION) return;
        var units = new JComboBox<>(RobotMesh.Units.values());
        var up = new JComboBox<>(new String[]{"Z up", "Y up"});
        var heading = new JComboBox<>(new String[]{"0°", "90°", "180°", "270°"});
        var options = new JPanel(new GridLayout(3, 2, 8, 8));
        options.add(label("CAD units", 13, TEXT)); options.add(units);
        options.add(label("Up axis", 13, TEXT)); options.add(up);
        options.add(label("Rotate around up axis", 13, TEXT)); options.add(heading);
        if (JOptionPane.showConfirmDialog(window, options, "Robot CAD alignment", JOptionPane.OK_CANCEL_OPTION)
                != JOptionPane.OK_OPTION) return;
        var path = file.getSelectedFile().toPath();
        var selectedUnits = (RobotMesh.Units) units.getSelectedItem();
        int rotation = heading.getSelectedIndex() * 90;
        boolean yUp = up.getSelectedIndex() == 1;
        loadMesh(path, selectedUnits, rotation, yUp);
    }
    private void loadMesh(Path path, RobotMesh.Units units, int rotation, boolean yUp) {
        loadCad.setEnabled(false);
        clearCad.setEnabled(false);
        cadModel.setText("Loading robot model…");
        new SwingWorker<RobotMesh, Void>() {
            @Override protected RobotMesh doInBackground() throws IOException {
                return RobotMesh.load(path, units, rotation, yUp);
            }
            @Override protected void done() {
                try {
                    setMesh(get());
                } catch (InterruptedException ex) {
                    Thread.currentThread().interrupt();
                    setMesh(arena3d.mesh);
                } catch (java.util.concurrent.ExecutionException ex) {
                    setMesh(arena3d.mesh);
                    JOptionPane.showMessageDialog(window, ex.getCause().getMessage(), "Robot CAD", JOptionPane.ERROR_MESSAGE);
                } finally {
                    loadCad.setEnabled(true);
                }
            }
        }.execute();
    }
    private void setMesh(RobotMesh mesh) {
        arena3d.mesh = mesh;
        cadModel.setText(mesh == null ? "Default robot model" : World.limit(mesh.name(), 40));
        cadModel.setToolTipText(mesh == null ? null : mesh.name());
        clearCad.setEnabled(mesh != null);
        arena3d.repaint();
    }
    private JFileChooser chooser() {
        var dialog = new JFileChooser();
        dialog.setFileFilter(new FileNameExtensionFilter("Java source (*.java)", "java"));
        if (sourcePath != null) dialog.setSelectedFile(sourcePath.toFile());
        return dialog;
    }
    private void openSource() {
        if (!replaceSource()) return;
        var dialog = chooser();
        if (dialog.showOpenDialog(window) != JFileChooser.APPROVE_OPTION) return;
        try {
            Path selected = dialog.getSelectedFile().toPath();
            selectSource(null, selected, Files.readString(selected));
        } catch (IOException ex) { showError(ex); }
    }
    private void saveSource() {
        if (projectManifest != null) return;
        var dialog = chooser();
        if (sourcePath == null) dialog.setSelectedFile(new java.io.File("RobotCode.java"));
        if (dialog.showSaveDialog(window) != JFileChooser.APPROVE_OPTION) return;
        Path file = dialog.getSelectedFile().toPath();
        if (Files.exists(file) && JOptionPane.showConfirmDialog(window, "Overwrite " + file.getFileName() + "?",
                "Save Java", JOptionPane.YES_NO_OPTION) != JOptionPane.YES_OPTION) return;
        try {
            Files.writeString(file, editor.getText());
            sourcePath = file;
            sourceLabel.setText(World.limit(file.getFileName().toString(), 40));
        } catch (IOException ex) { showError(ex); }
    }
    private JMenuItem menuItem(String text, String url) {
        var item = new JMenuItem(text);
        item.addActionListener(e -> {
            try { Desktop.getDesktop().browse(URI.create(url)); }
            catch (Exception ex) { showError(ex); }
        });
        return item;
    }
    private void showError(Exception ex) {
        JOptionPane.showMessageDialog(window, ex.getMessage(), "DuckSim", JOptionPane.ERROR_MESSAGE);
    }

    private static void configureTheme() {
        for (String key : new String[]{"Panel.background", "Viewport.background", "TabbedPane.background",
                "MenuBar.background", "Menu.background", "MenuItem.background", "CheckBox.background",
                "OptionPane.background", "Spinner.background", "ScrollBar.background"}) UIManager.put(key, PANEL);
        for (String key : new String[]{"TabbedPane.foreground", "Menu.foreground", "MenuItem.foreground",
                "CheckBox.foreground", "OptionPane.messageForeground"}) UIManager.put(key, TEXT);
        for (String key : new String[]{"Button.background", "ComboBox.background", "TabbedPane.selected"}) UIManager.put(key, new Color(43, 58, 76));
        UIManager.put("ComboBox.foreground", TEXT);
        UIManager.put("Button.foreground", TEXT);
    }
    private static JTextArea textArea(int size) {
        var area = new JTextArea();
        area.setFont(new Font(Font.MONOSPACED, Font.PLAIN, size));
        area.setBackground(new Color(16, 24, 36));
        area.setForeground(TEXT);
        area.setCaretColor(YELLOW);
        area.setBorder(new EmptyBorder(10, 10, 10, 10));
        return area;
    }
    private static JPanel card(LayoutManager layout) {
        var panel = new JPanel(layout);
        panel.setBackground(PANEL);
        return panel;
    }
    private static JLabel label(String text, int size, Color color) {
        var result = new JLabel(text);
        result.setFont(new Font(Font.SANS_SERIF, Font.BOLD, size));
        result.setForeground(color);
        return result;
    }
    private static JButton button(String text) {
        var result = new JButton(text) {
            @Override protected void paintComponent(Graphics graphics) {
                var g = (Graphics2D) graphics.create();
                g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
                Color fill = getBackground();
                if (!isEnabled()) fill = PANEL;
                else if (getModel().isPressed()) fill = fill.darker();
                else if (getModel().isRollover()) fill = fill.brighter();
                g.setColor(fill);
                g.fillRoundRect(0, 0, getWidth(), getHeight(), 9, 9);
                if (hasFocus()) {
                    g.setColor(MUTED);
                    g.drawRoundRect(1, 1, getWidth() - 3, getHeight() - 3, 7, 7);
                }
                g.dispose();
                super.paintComponent(graphics);
            }
        };
        result.setBackground(new Color(35, 48, 65));
        result.setForeground(TEXT);
        result.setContentAreaFilled(false);
        result.setRolloverEnabled(true);
        result.setFocusPainted(false);
        result.setBorder(new EmptyBorder(6, 10, 6, 10));
        return result;
    }
    private static JScrollPane scroll(Component content) {
        var pane = new JScrollPane(content);
        pane.setBorder(null);
        pane.getVerticalScrollBar().setUnitIncrement(18);
        return pane;
    }
    private static void styleCombo(JComboBox<?> combo) {
        combo.setUI(new BasicComboBoxUI() {
            @Override protected JButton createArrowButton() {
                var arrow = button("▾");
                arrow.setBorder(new EmptyBorder(0, 5, 0, 7));
                arrow.setBackground(PANEL);
                return arrow;
            }
            @Override public void paintCurrentValueBackground(Graphics g, Rectangle bounds, boolean focus) {
                g.setColor(PANEL);
                g.fillRect(bounds.x, bounds.y, bounds.width, bounds.height);
            }
        });
        combo.setRenderer(new DefaultListCellRenderer() {
            @Override public Component getListCellRendererComponent(JList<?> list, Object value,
                    int index, boolean selected, boolean focus) {
                super.getListCellRendererComponent(list, value, index, selected, focus);
                setBorder(new EmptyBorder(4, 8, 4, 4));
                setForeground(TEXT);
                setBackground(index >= 0 && selected ? new Color(45, 60, 80) : PANEL);
                return this;
            }
        });
        combo.setBackground(PANEL);
        combo.setBorder(BorderFactory.createLineBorder(new Color(53, 70, 92)));
    }
    private static final class WorkbenchTabs extends BasicTabbedPaneUI {
        @Override protected Insets getTabInsets(int placement, int index) { return new Insets(6, 7, 6, 7); }
        @Override protected Insets getContentBorderInsets(int placement) { return new Insets(0, 0, 0, 0); }
        @Override protected void paintTabArea(Graphics g, int placement, int selected) {
            int rows = getTabRunCount(tabPane);
            if (rows > 0) {
                g.setColor(BG);
                g.fillRect(0, 0, tabPane.getWidth(), calculateTabAreaHeight(placement, rows, maxTabHeight));
            }
            super.paintTabArea(g, placement, selected);
        }
        @Override protected void paintContentBorder(Graphics g, int placement, int selected) {}
        @Override protected void paintFocusIndicator(Graphics g, int placement, Rectangle[] rects,
                int index, Rectangle icon, Rectangle text, boolean selected) {}
        @Override protected void paintTabBorder(Graphics g, int placement, int index, int x, int y,
                int width, int height, boolean selected) {}
        @Override protected void paintTabBackground(Graphics g, int placement, int index, int x, int y,
                int width, int height, boolean selected) {
            g.setColor(selected ? PANEL : BG);
            g.fillRect(x, y, width, height);
            if (selected) {
                g.setColor(YELLOW);
                g.fillRect(x + 6, y + height - 2, width - 12, 2);
            }
        }
    }
    private static Image icon() {
        var image = new java.awt.image.BufferedImage(64, 64, java.awt.image.BufferedImage.TYPE_INT_ARGB);
        var g = image.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g.setColor(PANEL); g.fillRoundRect(0, 0, 64, 64, 16, 16);
        g.setColor(YELLOW); g.fillOval(10, 28, 42, 23); g.fillOval(29, 12, 23, 27);
        g.setColor(new Color(255, 144, 56)); g.fillRoundRect(45, 25, 13, 8, 5, 5);
        g.setColor(BG); g.fillOval(42, 19, 5, 5);
        g.dispose();
        return image;
    }
}
