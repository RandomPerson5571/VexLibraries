#include "guanlog/pros.hpp"
// Global lifetime: tasks must never outlive this instance.
guanlog::Telemetry<> telemetry;
void telemetryWorker(void*) {
    // Choose a unique path per run if keeping multiple recordings.
    telemetry.openLog("/usd/telemetry.gt1");
    while (true) { telemetry.service(100); pros::delay(10); }
}
void startTelemetry() {
    static pros::Task worker(telemetryWorker, nullptr, TASK_PRIORITY_DEFAULT,
                             TASK_STACK_DEPTH_DEFAULT, "guanlog");
}
// Call startTelemetry() once from initialize(). Publish in your existing loops:
void publishDrive(double leftRPM, double rightRPM, double x, double error) {
    telemetry.publish("drive.left.rpm", leftRPM);
    telemetry.publish("drive.right.rpm", rightRPM);
    telemetry.publish("pose.x_in", x);
    telemetry.publish("controller.error", error, false); // SD only
}
