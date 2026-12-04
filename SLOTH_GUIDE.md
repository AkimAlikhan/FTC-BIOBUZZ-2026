# Sloth: upload code in ~2 seconds

[Sloth](https://github.com/Dairy-Foundation/Sloth) sends **only your TeamCode changes** to the robot instead of
reinstalling the whole app. A normal install takes 30–60 s; a Sloth deploy takes about 2 s.

It's already set up in this project (`TeamCode/build.gradle`): the `dev.frozenmilk.sinister.sloth.load`
plugin + `dev.frozenmilk.sinister:Sloth:0.3.2`. Pedro's AutoTune uses the same Sloth version, so they
work together.

---

## One-time setup

### 1. Do one normal install first
Sloth needs the current app on the robot before it can send changes.
Connect to the robot and press the normal **Run ▶** (TeamCode) once, the old way.

### 2. Clear OnBotJava / External Libraries from the robot
Sloth 0.3.2 **crashes** if the robot has OnBotJava files or External Libraries.
On the Control Hub's **Program and Manage** page (robot Wi-Fi, http://192.168.43.1:8080), delete any
OnBotJava files and external libraries. If you can't see them there, in Android Studio open
**View → Tool Windows → Device Explorer** (robot connected) and empty these folders:
```
/storage/emulated/0/FIRST/ExternalLibraries/
/storage/emulated/0/FIRST/java/src/
/storage/emulated/0/FIRST/java/srcBackups/
/storage/emulated/0/FIRST/java/build/jars/
```

### 3. Add the `deploySloth` run configuration
1. Top bar → the run configuration dropdown (says **TeamCode**) → **Edit Configurations…**
2. **+** → **Gradle**.
3. Name it `deploySloth`. In **Run** (tasks) type `deploySloth`. In **Gradle project** pick `:TeamCode`.
   Android Studio won't auto-complete the task name: just type it, it works.
4. **OK**.

### 4. Make the normal install clean up Sloth first
So a full install never mixes with old Sloth code:
1. **Edit Configurations…** → select **TeamCode** (the normal Android App one).
2. Under **Before launch**, click **+** → **Run Gradle task**.
3. **Gradle project:** type `:TeamCode` (pick it from the list). **Tasks:** `removeSlothRemote`.
4. Use the arrows to move `removeSlothRemote` to the **top** of the Before launch list. **OK**.

Done. You now have two buttons in the dropdown: **TeamCode** (full install) and **deploySloth** (fast).

---

## Every day

1. Connect the laptop to the robot (robot Wi-Fi, or USB), the same way you do for a normal install.
2. Change code in `TeamCode`.
3. Pick **deploySloth** in the dropdown → **Run ▶**. Takes about 2 seconds.
4. **Stop the running OpMode** (if one is running) and start it again. Sloth swaps in the new code
   when an OpMode ends, so it's safe to deploy while code is running.

The changes stay on the robot after restarts and power-offs.

## When you must do a FULL install (TeamCode ▶) instead

Sloth only hot-reloads code in the `org.firstinspires.ftc.teamcode` package. Use the normal install when you:
- change any `build.gradle` / `build.dependencies.gradle` file, or add/update a library (Pedro, SDK, …),
- change anything outside `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` (e.g. `FtcRobotController`),
- add or remove `@Pinned` on a class,
- see something weird after a Sloth deploy (a crash that the code shouldn't cause, old behavior still running).

When in doubt: full install once, then go back to deploySloth.

## Troubleshooting

| Problem | Fix |
|---|---|
| Crash with "unable to load class" | OnBotJava files / External Libraries on the robot: step 2 above |
| `deploySloth` can't find the robot | Same connection as a normal install: on the robot Wi-Fi, or USB. Try a normal install once |
| Changes don't show up | Stop the OpMode and start it again; Sloth loads changes when an OpMode ends |
| "Unable to delete directory … build" | OneDrive locking files: pause OneDrive, or move the project out of OneDrive |
| Anything else | Do a full install (TeamCode ▶), then deploySloth again |
