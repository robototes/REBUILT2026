
package frc.robot.subsystems.auto.BLine;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.tunable.Selectable;

public class LazyAutoChooser {

    private final Selectable<String> impl = new Selectable<>();

    private final Map<String, Supplier<Command>> choices =
            new LinkedHashMap<>();

    private Command selectedAuto = Commands.none();

    private String constructedFor = null;

    public LazyAutoChooser() {
        impl.onChange((name, value) -> updateSelected(value));
    }

    /**
     * Registers the default autonomous command.
     *
     * @param name the option name
     * @param commandSupplier supplier for constructing the command
     */
    public void addDefault(String name, Supplier<Command> commandSupplier) {
        choices.put(name, commandSupplier);
        impl.addDefault(name, name);
    }

    /**
     * Registers an additional autonomous command.
     *
     * @param name the option name
     * @param commandSupplier supplier for constructing the command
     */
    public void add(String name, Supplier<Command> commandSupplier) {
        choices.put(name, commandSupplier);
        impl.add(name, name);
    }

    /**
     * Constructs the selected autonomous command when necessary.
     */
    private void updateSelected(String selectedName) {
        Supplier<Command> supplier = choices.get(selectedName);

        if (supplier == null) {
            selectedAuto = Commands.none();
            constructedFor = selectedName;
            return;
        }

        selectedAuto = supplier.get();
        constructedFor = selectedName;
    }

    /**
     * Returns the currently selected autonomous command.
     *
     * @return selected autonomous command
     */
    public Command selectedCommand() {
        String selectedName = impl.getSelectedName();

        // Handles initial selection and ensures the command exists.
        if (selectedAuto == null || !selectedName.equals(constructedFor)) {
            updateSelected(selectedName);
        }

        return selectedAuto;
    }

    /**
     * Returns the selected autonomous option name.
     */
    public String getSelectedName() {
        return impl.getSelectedName();
    }

    /**
     * Returns the underlying Selectable instance for publishing.
     */
    public Selectable<String> getImpl() {
        return impl;
    }
}
