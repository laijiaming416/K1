ANNOUNCEMENTS = {'welcome': '初始化已完成，欢迎使用。', 'mapping': '建图模式已开启，可以开始建图。', 'navigation_start': '正在开启导航模式。', 'mapping_end': '建图结束。', 'navigation': '导航模式已开启，请发布指令。'}


class ModeVoice:
    def __init__(self):
        self.mode = None
        self.stable_mode = None
        self.announced_mode = None
        self.last_mission = None
        self.asr_ready = False
        self.tts_idle = False
        self.chat_ready = False
        self.welcomed = False
        self.transitions = []

    def set_mode(self, mode):
        if mode == self.mode:
            return False
        self.mode = mode
        if mode in ('mapping', 'navigation') and mode != self.stable_mode:
            self.stable_mode = mode
            self.announced_mode = None
        self.last_mission = None
        return True

    def transition(self, event):
        if event in ('navigation_start', 'mapping_end') and self.welcomed:
            self.transitions.append(event)

    def mission_state(self, state, now):
        if self.mode == 'navigation':
            self.last_mission = None if state in ('error', 'loading') else now

    def tasks_allowed(self, now):
        return (self.mode == 'navigation' and self.last_mission is not None
                and now - self.last_mission < 3.0)

    def announcements(self, now):
        if not self.asr_ready or not self.tts_idle:
            return []
        ready = self.mode == 'mapping' or self.tasks_allowed(now)
        notices = []
        if not self.welcomed:
            if not ready or not self.chat_ready:
                return []
            self.welcomed = True
            notices.append('welcome')
        notices.extend(self.transitions)
        self.transitions.clear()
        if ready and self.mode != self.announced_mode:
            self.announced_mode = self.mode
            notices.append(self.mode)
        return [ANNOUNCEMENTS[key] for key in notices]
