import omni.kit.app
import omni.timeline

timeline = omni.timeline.get_timeline_interface()
timeline.stop()
for _ in range(10):
    await omni.kit.app.get_app().next_update_async()  # noqa: F704
print(f"stopped: {timeline.is_stopped()}")
