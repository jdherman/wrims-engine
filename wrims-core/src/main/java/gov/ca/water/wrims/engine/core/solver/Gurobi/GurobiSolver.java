package gov.ca.water.wrims.engine.core.solver.Gurobi;

import com.gurobi.gurobi.*;

import java.io.File;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.Map;
import java.util.Iterator;
import java.util.Set;
import java.util.ArrayList;
import java.util.Collections;

import gov.ca.water.wrims.engine.core.commondata.wresldata.Dvar;
import gov.ca.water.wrims.engine.core.commondata.wresldata.StudyDataSet;
import gov.ca.water.wrims.engine.core.commondata.wresldata.WeightElement;
import gov.ca.water.wrims.engine.core.commondata.wresldata.Param;
import gov.ca.water.wrims.engine.core.commondata.solverdata.*;
import gov.ca.water.wrims.engine.core.components.ControlData;
import gov.ca.water.wrims.engine.core.components.FilePaths;
import gov.ca.water.wrims.engine.core.components.IntDouble;
import gov.ca.water.wrims.engine.core.components.Error;
import gov.ca.water.wrims.engine.core.evaluator.DataTimeSeries;
import gov.ca.water.wrims.engine.core.evaluator.DssOperation;
import gov.ca.water.wrims.engine.core.evaluator.EvalConstraint;
import gov.ca.water.wrims.engine.core.ilp.ILP;

public class GurobiSolver {

    public static Map<String, Double> varDoubleMap;
    static GRBEnv env;
    static GRBModel model;
    int modelStatus;
    Map<String, GRBVar> varMap = new HashMap<String, GRBVar>();

    public GurobiSolver() throws GRBException {

        setDVars();
        setConstraints();
        model.optimize();
        assignDvar();
        Output();

    }

    public static void initialize() {

        try {
            //env   = new GRBEnv("TestGurobi.log");
            env = new GRBEnv();
            env.set(GRB.IntParam.LogToConsole, 0);
            //env.set(GRB.IntParam.Presolve, 0);
        } catch (GRBException e) {
            e.printStackTrace();
        }

    }

    public static void setLp(String CplexLpFilePath) {

        try {
            env.resetParams(); // reset Gurobi default values (may not be needed)
            env.set(GRB.IntParam.LogToConsole, 0);
            env.set(GRB.IntParam.Threads, 1);
            model = new GRBModel(env, CplexLpFilePath);
        } catch (GRBException e) {
            Error.addSolvingError("File not found: " + CplexLpFilePath);
            //e.printStackTrace();
        }

    }

    public static void solveDirect() {

        try {
            env.resetParams();
            env.set(GRB.IntParam.LogToConsole, 0);
            env.set(GRB.IntParam.Threads, 1);
            model = new GRBModel(env);
            buildDirectModel();
            solve();
        } catch (GRBException e) {
            Error.addSolvingError("Error code: " + e.getErrorCode() + ". " + e.getMessage());
        }

    }

    public static void dispose() {

        try {
            model.dispose();
            //env.release(); // release license
            env.dispose();
        } catch (GRBException e) {
            // TODO Auto-generated catch block
            e.printStackTrace();
        }

    }

    public static void solve() {

        LpResult result = new LpResult();

        try {

            long beginT = System.currentTimeMillis();
            model.optimize();
            long endT = System.currentTimeMillis();
            ILP.writeNoteLn(ILP.getYearMonthCycle(), String.format("%9.6f", (endT - beginT) / 1000.0), ILP._noteFile_gurobi_time);

            int optimstatus = model.get(GRB.IntAttr.Status);
            result.status = model.get(GRB.IntAttr.Status);

            if (optimstatus == GRB.Status.INF_OR_UNBD) {

                System.out.println("Infeasible, rerunning with custom parameters");

                // parameters determined by DWR to help infeasible cases
                // model.getEnv().set(GRB.IntParam.Presolve, 0);
                model.set(GRB.DoubleParam.FeasibilityTol, 1e-4); // default 1e-6
                model.set(GRB.DoubleParam.IntFeasTol, 1e-4); // default 1e-5
                model.set(GRB.IntParam.MIPFocus, 1); // default 0
                model.set(GRB.IntParam.ZeroObjNodes, 1000); // default -1;

                model.optimize();
                optimstatus = model.get(GRB.IntAttr.Status);
                result.status = model.get(GRB.IntAttr.Status);
                //reset env
                env = new GRBEnv();
                env.set(GRB.IntParam.LogToConsole, 0);
                env.set(GRB.IntParam.Threads, 1);
            }

            if (optimstatus == GRB.Status.OPTIMAL) {

                double objval = model.get(GRB.DoubleAttr.ObjVal);
                //System.out.println("Optimal objective: " + objval);


                GRBVar[] allVars = model.getVars();
                //  String[] allVarNames = model.get(GRB.StringAttr.VarName,allVars);
                //  double[] allValues = model.get(GRB.DoubleAttr.X,allVars);

                result.varNames = model.get(GRB.StringAttr.VarName, allVars);
                result.varValues = model.get(GRB.DoubleAttr.X, allVars);

                ControlData.gurobi_objective = objval;
                String objValueStr = Double.toString(objval);

                // ILP.writeNoteLn(ILP.getYearMonthCycle(), String.format("%9.6f", (endT - beginT) / 1000.0), ILP._noteFile_gurobi_time);
                ILP.writeNoteLn(ILP.getYearMonthCycle(), objValueStr, ILP._noteFile_gurobi_obj);

                collectDvar(result);
                assignDvar();

            } else if (optimstatus == GRB.Status.INFEASIBLE || optimstatus == GRB.Status.INF_OR_UNBD) {

                Error.addSolvingError("Model is infeasible");
                //System.out.println("Model is infeasible");

                // Compute and write out IIS
                String IISFilePath = new File(FilePaths.mainDirectory, "Gurobi_infeasible.ilp").getAbsolutePath();
                model.computeIIS();
                model.write(IISFilePath);
            } else if (optimstatus == GRB.Status.UNBOUNDED) {
                Error.addSolvingError("Model is unbounded");
                //System.out.println("Model is unbounded");
            } else {
                Error.addSolvingError("Optimization was stopped with status = " + optimstatus);
            }

            // Dispose of model
            model.dispose();

        } catch (GRBException e) {

            Error.addSolvingError("Error code: " + e.getErrorCode() + ". " + e.getMessage());
        }
        //return result;
    }

    public static void assignDvar() {
        Map<String, Map<String, IntDouble>> varCycleValueMap = ControlData.currStudyDataSet.getVarCycleValueMap();
        Map<String, Map<String, IntDouble>> varTimeArrayCycleValueMap = ControlData.currStudyDataSet.getVarTimeArrayCycleValueMap();
        Set<String> dvarUsedByLaterCycle = ControlData.currModelDataSet.dvarUsedByLaterCycle;
        Set<String> dvarTimeArrayUsedByLaterCycle = ControlData.currModelDataSet.dvarTimeArrayUsedByLaterCycle;
        ArrayList<String> timeArrayDvList = ControlData.currModelDataSet.timeArrayDvList;
        String model = ControlData.currCycleName;

        StudyDataSet sds = ControlData.currStudyDataSet;
        ArrayList<String> varCycleIndexList = sds.getVarCycleIndexList();
        ArrayList<String> dvarTimeArrayCycleIndexList = sds.getDvarTimeArrayCycleIndexList();
        Map<String, Map<String, IntDouble>> varCycleIndexValueMap = sds.getVarCycleIndexValueMap();

        Map<String, Dvar> dvarMap = SolverData.getDvarMap();
        Set dvarCollection = dvarMap.keySet();
        Iterator dvarIterator = dvarCollection.iterator();

        // Debugging
        // HashSet<String> extraDv1 = new HashSet<String>(dvarMap.keySet());
        // extraDv1.removeAll(varDoubleMap.keySet());
        // HashSet<String> extraDv2 = new HashSet<String>(varDoubleMap.keySet());
        // extraDv2.removeAll(dvarMap.keySet());

        // System.out.println("Variables in dvarMap not in varDoubleMap: ");
        // System.out.println(extraDv1);
        // System.out.println("Variables in varDoubleMap not in dVarMap: ");
        // System.out.println(extraDv2);

        // JH Dec 2025: edits to try to patch like CBC does
        // add missing keys to varDoubleMap with default value 0 or lower bound
        HashSet<String> extraDv = new HashSet<String>(dvarMap.keySet());
        extraDv.removeAll(varDoubleMap.keySet());

        for (String dvName: extraDv) {
            Dvar dvar = dvarMap.get(dvName);
            double value=0;
            if (dvar.lowerBoundValue.doubleValue()>0) { value = dvar.lowerBoundValue.doubleValue();}
            varDoubleMap.put(dvName, value);
        }
        // end patch

        while (dvarIterator.hasNext()) {
            String dvName = (String) dvarIterator.next();
            Dvar dvar = dvarMap.get(dvName);

            double value = -77777777;
            try {
                value = varDoubleMap.get(dvName);
            } catch (Exception e) {
                System.err.println("Error: dvName not found in varDoubleMap: " + dvName);
                System.exit(1); // Exit with an error status

                //value = 0;  // TODO: warning!! needs work here!!
                //System.out.println(" This dvName not found: "+ dvName);
                //continue;
                // try {
                //     value = (Double) dvar.getData().getData(); // use whatever is in the container.
                // } catch (Exception e2) {
                //     value = -77777777; // TODO: if this value is used, then this is probably an error in the wresl code. need to give warning.
                // }
            }
            IntDouble id = new IntDouble(value, false);
            dvar.setData(id);
            if (dvarUsedByLaterCycle.contains(dvName)) {
                varCycleValueMap.get(dvName).put(model, id);
            } else if (dvarTimeArrayUsedByLaterCycle.contains(dvName)) {
                if (varTimeArrayCycleValueMap.containsKey(dvName)) {
                    varTimeArrayCycleValueMap.get(dvName).put(model, dvar.data);
                } else {
                    Map<String, IntDouble> cycleValue = new HashMap<String, IntDouble>();
                    cycleValue.put(model, dvar.data);
                    varTimeArrayCycleValueMap.put(dvName, cycleValue);
                }
            }
            if (varCycleIndexList.contains(dvName) || dvarTimeArrayCycleIndexList.contains(dvName)) {
                if (varCycleIndexValueMap.containsKey(dvName)) {
                    varCycleIndexValueMap.get(dvName).put(model, dvar.data);
                } else {
                    Map<String, IntDouble> cycleValue = new HashMap<String, IntDouble>();
                    cycleValue.put(model, dvar.data);
                    varCycleIndexValueMap.put(dvName, cycleValue);
                }
            }
            String entryNameTS = DssOperation.entryNameTS(dvName, ControlData.timeStep);
            DataTimeSeries.saveDataToTimeSeries(dvName, entryNameTS, value, dvar);
            if (timeArrayDvList.contains(dvName)) {
                entryNameTS = DssOperation.entryNameTS(dvName + "__fut__0", ControlData.timeStep);
                DataTimeSeries.saveDataToTimeSeries(entryNameTS, value, dvar, 0);
            }
        }

        if (ControlData.showRunTimeMessage) {
            System.out.println("Objective Value: " + ControlData.lpsolve_objective);
            System.out.println("Assign Dvar Done.");
        }
    }

    private static void collectDvar(LpResult lpResult) {

        //Map<String, Dvar> dvarMap=SolverData.getDvarMap();
        varDoubleMap = new HashMap<String, Double>();

        for (int i = 0; i < lpResult.varValues.length; i++) {

            //System.out.println(lpResult.varNames[i]+":"+lpResult.varValues[i]);
            varDoubleMap.put(lpResult.varNames[i], lpResult.varValues[i]);

            // TODO: add the following line before sending the problem to the solver using direct link.
            // it's too late here. need to assign value.
            //if (!dvarMap.containsKey(lpResult.varNames[i])) addConditionalSlackSurplusToDvarMap(dvarMap, lpResult.varNames[i]);

        }

    }

    private static void buildDirectModel() throws GRBException {

        Map<String, Dvar> dvarMap = SolverData.getDvarMap();
        Map<String, WeightElement> activeWeightMap = getActiveWeightMap();
        Map<String, GRBVar> directVarMap = new HashMap<String, GRBVar>();

        for (String dvarName : dvarMap.keySet()) {
            Dvar dvar = dvarMap.get(dvarName);
            double lb = dvar.lowerBoundValue.doubleValue();
            double ub = dvar.upperBoundValue.doubleValue();
            char vtype = dvar.integer.equalsIgnoreCase(Param.yes) ? GRB.INTEGER : GRB.CONTINUOUS;
            double obj = 0.0;
            WeightElement weightElement = activeWeightMap.get(dvarName);
            if (weightElement != null) {
                obj = weightElement.getValue();
            }
            GRBVar gv = model.addVar(lb, ub, obj, vtype, dvarName);
            directVarMap.put(dvarName, gv);
        }

        model.set(GRB.IntAttr.ModelSense, GRB.MAXIMIZE);
        model.update();
        addDirectConstraints(directVarMap);
    }

    private static void addDirectConstraints(Map<String, GRBVar> directVarMap) throws GRBException {

        Map<String, EvalConstraint> constraintMap = SolverData.getConstraintDataMap();
        ArrayList<String> sortedConstraint = new ArrayList<String>(constraintMap.keySet());
        Collections.sort(sortedConstraint);

        for (String constraintName : sortedConstraint) {
            EvalConstraint ec = constraintMap.get(constraintName);
            if (ec.getEvalExpression().isNumeric()) {
                continue; // skip trivial constraint
            }

            GRBLinExpr expr = new GRBLinExpr();
            ArrayList<String> sortedTerm = new ArrayList<String>(ec.getEvalExpression().getMultiplier().keySet());
            Collections.sort(sortedTerm);

            for (String multName : sortedTerm) {
                double coef = ec.getEvalExpression().getMultiplier().get(multName).getData().doubleValue();
                GRBVar var = directVarMap.get(multName);
                if (var == null) {
                    String multNameNorm = multName.trim();
                    String multNameLower = multNameNorm.toLowerCase();
                    if (multNameLower.startsWith("slack__") || multNameLower.startsWith("surplus__")) {
                        var = model.addVar(0.0, 1.0e23, 0.0, GRB.CONTINUOUS, multName);
                        directVarMap.put(multName, var);
                    } else {
                        System.out.println("Gurobi direct build missing var diagnostics:");
                        System.out.println(debugVarName(multName, "raw"));
                        System.out.println(debugVarName(multNameNorm, "trim"));
                        System.out.println(debugVarName(multNameLower, "lower"));
                        Error.addSolvingError("Missing variable in Gurobi direct build: " + multName);
                        continue;
                    }
                }
                expr.addTerm(coef, var);
            }

            String sign = ec.getSign();
            double rhs = -ec.getEvalExpression().getValue().getData().doubleValue();
            if (sign.equals("=")) {
                model.addConstr(expr, GRB.EQUAL, rhs, constraintName);
            } else if (sign.equals("<") || sign.equals("<=")) {
                model.addConstr(expr, GRB.LESS_EQUAL, rhs, constraintName);
            } else if (sign.equals(">") || sign.equals(">=")) {
                model.addConstr(expr, GRB.GREATER_EQUAL, rhs, constraintName);
            }
        }
    }

    private static Map<String, WeightElement> getActiveWeightMap() {

        Map<String, WeightElement> activeWeightMap = new HashMap<String, WeightElement>();

        for (String usedSlackSurplus : ControlData.currModelDataSet.usedWtSlackSurplusList) {
            activeWeightMap.put(usedSlackSurplus, SolverData.getWeightSlackSurplusMap().get(usedSlackSurplus));
        }

        activeWeightMap.putAll(SolverData.getWeightMap());

        return activeWeightMap;
    }

    private static String debugVarName(String name, String label) {
        if (name == null) {
            return label + ": <null>";
        }
        StringBuilder sb = new StringBuilder();
        sb.append(label).append(": len=").append(name.length()).append(" value=[");
        for (int i = 0; i < name.length(); i++) {
            char ch = name.charAt(i);
            if (ch >= 32 && ch <= 126) {
                sb.append(ch);
            } else {
                sb.append(String.format("\\u%04x", (int) ch));
            }
        }
        sb.append("] codepoints=[");
        for (int i = 0; i < name.length(); i++) {
            if (i > 0) sb.append(' ');
            sb.append(String.format("%04x", (int) name.charAt(i)));
        }
        sb.append("]");
        sb.append(" startsWith(slack__)= ").append(name.startsWith("slack__"));
        sb.append(" startsWith(surplus__)= ").append(name.startsWith("surplus__"));
        sb.append(" contains(slack)= ").append(name.toLowerCase().contains("slack"));
        sb.append(" contains(surplus)= ").append(name.toLowerCase().contains("surplus"));
        return sb.toString();
    }

    public static void addConditionalSlackSurplusToDvarMap(Map<String, Dvar> dvarMap, String multName) {
        Dvar dvar = new Dvar();
        dvar.upperBoundValue = 1.0e23;
        dvar.lowerBoundValue = 0.0;
        dvarMap.put(multName, dvar);
    }

    public void setDVars() throws GRBException {
        Map<String, Dvar> DvarMap = SolverData.getDvarMap();
        Set DvarCollection = DvarMap.keySet();
        Iterator dvarIterator = DvarCollection.iterator();

        while (dvarIterator.hasNext()) {
            String dvarName = (String) dvarIterator.next();
            Dvar dvar = DvarMap.get(dvarName);
            double testWeight = 0;

            Map<String, WeightElement> weightMap = SolverData.getWeightMap();
            Set weightCollection = weightMap.keySet();
            Iterator weightIterator = weightCollection.iterator();
            String weightName = (String) weightIterator.next();

            double lb = dvar.lowerBoundValue.doubleValue();
            double ub = dvar.upperBoundValue.doubleValue();

            if (weightMap.containsKey(dvarName)) {
                double weight = -weightMap.get(dvarName).getValue();
                GRBVar gv = model.addVar(lb, ub, weight, GRB.CONTINUOUS, dvarName);
                varMap.put(dvarName, gv);

                testWeight = weight;
            } else {
                GRBVar VarName = model.addVar(lb, ub, 0, GRB.CONTINUOUS, dvarName);
                varMap.put(dvarName, VarName);
            }
            model.update();
        }
    }

    private void setConstraints() throws GRBException {
        Map<String, EvalConstraint> constraintMap = SolverData.getConstraintDataMap();
        Set constraintCollection = constraintMap.keySet();
        Iterator constraintIterator = constraintCollection.iterator();

        while (constraintIterator.hasNext()) {
            String constraintName = (String) constraintIterator.next();
            EvalConstraint ec = constraintMap.get(constraintName);
            HashMap<String, IntDouble> multMap = ec.getEvalExpression().getMultiplier();
            Set multCollection = multMap.keySet();
            Iterator multIterator = multCollection.iterator();
            GRBLinExpr expr = new GRBLinExpr();
            double[] jack = new double[multCollection.size() + 1];
            int counter = 1;

            while (multIterator.hasNext()) {
                String multName = (String) multIterator.next();
                double coef = multMap.get(multName).getData().doubleValue();
                GRBVar var = varMap.get(multName);
                expr.addTerm(coef, var);
                jack[counter] = coef;
                counter++;
            }
            if (ec.getSign().equals("=")) {
                model.addConstr(expr, GRB.EQUAL, -ec.getEvalExpression().getValue().getData().doubleValue(), constraintName);
            } else if (ec.getSign().equals("<") || ec.getSign().equals("<=")) {
                model.addConstr(expr, GRB.LESS_EQUAL, -ec.getEvalExpression().getValue().getData().doubleValue(), constraintName);
            } else if (ec.getSign().equals(">") || ec.getSign().equals(">=")) {
                model.addConstr(expr, GRB.GREATER_EQUAL, -ec.getEvalExpression().getValue().getData().doubleValue(), constraintName);
            }
        }
    }

    private void checkStatus() throws GRBException {
        int status = model.get(GRB.IntAttr.Status);
        if (status == GRB.Status.UNBOUNDED) {
            System.out.println("The model cannot be solved " + "because it is unbounded");
            return;
        }
        if (status == GRB.Status.OPTIMAL) {
            System.out.println("The optimal objective is " + model.get(GRB.DoubleAttr.ObjVal));
            return;
        }
        if (status != GRB.Status.INF_OR_UNBD && status != GRB.Status.INFEASIBLE) {
            System.out.println("Optimization was stopped with status " + status);
            return;
        }

        // do IIS
        System.out.println("The model is infeasible; computing IIS");
        LinkedList<String> removed = new LinkedList<String>();

        // Loop until we reduce to a model that can be solved
        while (true) {
            model.computeIIS();
            System.out.println("\nThe following constraint cannot be satisfied:");
            for (GRBConstr c : model.getConstrs()) {
                if (c.get(GRB.IntAttr.IISConstr) == 1) {
                    System.out.println(c.get(GRB.StringAttr.ConstrName));
                    // Remove a single constraint from the model
                    removed.add(c.get(GRB.StringAttr.ConstrName));
                    model.remove(c);
                    break;
                }
            }

            System.out.println();
            model.optimize();
            status = model.get(GRB.IntAttr.Status);

            if (status == GRB.Status.UNBOUNDED) {
                System.out.println("The model cannot be solved " + "because it is unbounded");
                return;
            }
            if (status == GRB.Status.OPTIMAL) {
                break;
            }
            if (status != GRB.Status.INF_OR_UNBD && status != GRB.Status.INFEASIBLE) {
                System.out.println("Optimization was stopped with status " + status);
                return;
            }
        }

        System.out.println("\nThe following constraints were removed " + "to get a feasible LP:");
        for (String s : removed) {
            System.out.print(s + " ");
        }
        System.out.println();
    }

    private void Output() throws GRBException {
        Map<String, Dvar> dvarMap = ControlData.currDvMap;
        Set dvarCollection = dvarMap.keySet();
        Iterator dvarIterator = dvarCollection.iterator();

        while (dvarIterator.hasNext()) {
            String dvName = (String) dvarIterator.next();
            Dvar dvar = dvarMap.get(dvName);
            System.out.print(dvName + ": " + dvar.getData().getData() + "\n");
        }

        System.out.println("Obj: " + model.get(GRB.DoubleAttr.ObjVal));
    }
}
