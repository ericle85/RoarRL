import java.io.File;
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.DecompInterface;
import ghidra.app.decompiler.DecompileResults;
import ghidra.app.util.bin.format.pdb2.pdbreader.AbstractPdb;
import ghidra.app.util.bin.format.pdb2.pdbreader.PdbParser;
import ghidra.app.util.bin.format.pdb2.pdbreader.PdbReaderOptions;
import ghidra.app.util.importer.MessageLog;
import ghidra.app.util.pdb.pdbapplicator.DefaultPdbApplicator;
import ghidra.app.util.pdb.pdbapplicator.PdbApplicatorOptions;
import ghidra.program.model.address.Address;
import ghidra.program.model.listing.Function;

public class ApplyMonzaPdb extends GhidraScript {
    public void run() throws Exception {
        File file = new File("/Users/ericle/reverseROAR/Monza/CarlaUE4/Binaries/Win64/CarlaUE4.pdb");
        PdbReaderOptions readerOptions = new PdbReaderOptions();
        PdbApplicatorOptions options = new PdbApplicatorOptions();
        MessageLog log = new MessageLog();
        println("PDB_READ_START");
        try (AbstractPdb pdb = PdbParser.parse(file, readerOptions, monitor)) {
            pdb.deserialize();
            println("PDB_DESERIALIZED");
            DefaultPdbApplicator applicator = new DefaultPdbApplicator(pdb, currentProgram, currentProgram.getDataTypeManager(), currentProgram.getImageBase(), options, monitor, log);
            applicator.applyNoAnalysisState();
            println("PDB_APPLIED " + log.toString());
        }
        String[][] targets = {{"CarlaSetSteeringInput", "140b46b60"}, {"UpdateSimulation4W", "140b9d480"}, {"TickVehicle", "140b9c280"}, {"PxVehicleUpdates", "146656c30"}, {"PxVehicleUpdate", "14665ef50"}, {"UpdateDrive4W", "146660010"}, {"ProcessSuspTireWheels", "146659120"}};
        DecompInterface decompiler = new DecompInterface();
        decompiler.openProgram(currentProgram);
        for (String[] target : targets) {
            Address address = toAddr(target[1]);
            disassemble(address);
            Function function = getFunctionAt(address);
            if (function == null) function = createFunction(address, target[0]);
            if (function == null) {
                println("FAILED " + target[0]);
                continue;
            }
            DecompileResults result = decompiler.decompileFunction(function, 120, monitor);
            println("START " + target[0] + " " + address);
            println(result.decompileCompleted() ? result.getDecompiledFunction().getC() : result.getErrorMessage());
            println("END " + target[0]);
        }
        decompiler.dispose();
    }
}
