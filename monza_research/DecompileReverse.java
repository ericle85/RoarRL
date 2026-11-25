import java.io.File;
import java.io.PrintWriter;
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.DecompInterface;
import ghidra.app.decompiler.DecompileResults;
import ghidra.program.model.address.Address;
import ghidra.program.model.listing.Function;

public class DecompileReverse extends GhidraScript {
    public void run() throws Exception {
        String[][] targets = {
            {"UDefaultMovementComponent::ProcessControl", "140b42220"},
            {"ACarlaWheeledVehicle::FlushVehicleControl", "140b40740"},
            {"ACarlaWheeledVehicle::ACarlaWheeledVehicle", "140b3a0f0"},
            {"UWheeledVehicleMovementComponent::SetTargetGear", "140b99fa0"},
            {"UWheeledVehicleMovementComponent::SetUseAutoGears", "140b9a500"},
            {"UWheeledVehicleMovementComponent::GetCurrentGear", "140b926e0"},
            {"UWheeledVehicleMovementComponent::CalcBrakeInput", "140b8ac90"},
            {"UWheeledVehicleMovementComponent::CalcThrottleInput", "140b8b050"},
            {"UWheeledVehicleMovementComponent::UpdateState", "140b9d530"},
            {"UWheeledVehicleMovementComponent::SetHandbrakeInput", "140b99940"},
            {"UWheeledVehicleMovementComponent::CalcHandbrakeInput", "140b8ad60"},
        };
        String[] args = getScriptArgs();
        DecompInterface decompiler = new DecompInterface();
        decompiler.openProgram(currentProgram);
        try (PrintWriter out = new PrintWriter(new File(args[0]))) {
            for (String[] target : targets) {
                Address address = toAddr(target[1]);
                disassemble(address);
                Function function = getFunctionAt(address);
                if (function == null) function = createFunction(address, target[0].replace("::", "_"));
                out.println("// " + target[0] + " @ 0x" + target[1]);
                if (function == null) {
                    out.println("// FAILED\n");
                    continue;
                }
                DecompileResults result = decompiler.decompileFunction(function, 120, monitor);
                out.println(result.decompileCompleted() ? result.getDecompiledFunction().getC() : "// " + result.getErrorMessage());
            }
        }
    }
}
