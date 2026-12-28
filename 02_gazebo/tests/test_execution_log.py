"""가상 화면 없이 Qt 로그 패널에 이벤트를 넣어 원문과 표시 상태를 비교한다."""
import json
import os
import unittest

from PyQt5.QtWidgets import QApplication

from services.execution_log import ExecutionLog


class ExecutionLogTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # 테스트는 simulator 컨테이너에서 실행하므로 실제 Gazebo 화면이 필요 없다.
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        cls.application = QApplication.instance() or QApplication([])

    def setUp(self):
        self.log = ExecutionLog()
        self.addCleanup(self.log.close)

    def send(self, raw):
        self.log.receive(raw, json.loads(raw))

    def test_original_and_pretty_print(self):
        """정렬한 JSON의 값이 동일하고, 해제하면 공백과 숫자 표현까지 일치해야 한다."""
        original = '{"number":1, "event":"measurement", "stage":"파지", "gap": 39.9600}'
        self.send(original)
        self.log.pretty.click()
        self.assertEqual(self.log.output.toPlainText(), json.dumps(json.loads(original), ensure_ascii=False, indent=2))
        self.log.pretty.click()
        self.assertEqual(self.log.output.toPlainText(), original)

    def test_round_filter(self):
        """1회차를 읽는 동안 2회차가 끝나도 화면은 유지하고, 전체 보기에서 모두 복원한다."""
        first = '{"event":"result","number":1,"result":"FAIL"}'
        second = '{"event":"result","number":2,"result":"PASS"}'
        end = '{"event":"end","number":2}'
        self.send(first)
        self.log.select(1)
        self.send(second)
        self.send(end)
        self.assertEqual(self.log.output.toPlainText(), first)
        self.log.show_all.click()
        self.assertEqual(self.log.output.toPlainText(), "\n".join([first, second, end]))

    def test_state_and_new_run(self):
        """주기 상태는 제외한다. 새 실행에는 이전 회차 필터나 원문이 남지 않아야 한다."""
        self.send('{"event":"result","number":2}')
        self.log.select(2)
        self.log.reset()
        self.send('{"event":"state"}')
        self.assertFalse(self.log.entries)
        self.send('{"event":"start","number":1}')
        self.assertEqual(self.log.output.toPlainText(), '{"event":"start","number":1}')

    def test_scroll_pause(self):
        """자동 스크롤을 꺼도 이벤트가 쌓이며 다시 활성화하면 끝으로 이동한다."""
        self.log.resize(950, 150)
        self.log.show()
        self.application.processEvents()
        self.log.follow.click()
        for number in range(1, 11):
            self.send(json.dumps(dict(event="measurement", number=number)))
        scrollbar = self.log.output.verticalScrollBar()
        self.assertGreater(scrollbar.maximum(), 0)
        self.assertEqual(scrollbar.value(), 0)
        self.assertEqual(self.log.visible_count, 10)
        self.log.follow.click()
        self.assertEqual(scrollbar.value(), scrollbar.maximum())
