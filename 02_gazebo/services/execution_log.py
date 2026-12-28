"""자동 이송 이벤트 원문을 이번 실행 동안만 보관하고, 선택한 회차를 표시한다."""
import json

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor, QSyntaxHighlighter
from PyQt5.QtWidgets import (
    QHBoxLayout, QLabel, QPlainTextEdit, QPushButton, QVBoxLayout, QWidget,
)


class EventColors(QSyntaxHighlighter):
    """원문을 수정하지 않고 단계, 결과, 실패 사유에만 색을 입힌다."""
    def highlightBlock(self, text):
        for key in ("stage", "event", "result", "reason", "recovery_reason"):
            prefix = f'"{key}": "'
            start = text.find(prefix)
            if start == -1:
                continue
            end = text.find('"', start + len(prefix))
            if end == -1:
                continue
            value = text[start + len(prefix):end]
            warning = key in ("reason", "recovery_reason") or value in ("FAIL", "INCOMPLETE", "rejected")
            self.setFormat(start, end + 1 - start, QColor("#ffad87" if warning else "#6fe2cd"))


class ExecutionLog(QWidget):
    def __init__(self):
        super().__init__()
        self.entries = []
        self.selected_number = None
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 6, 16, 10)
        layout.setSpacing(6)
        toolbar = QHBoxLayout()
        layout.addLayout(toolbar)
        toolbar.addWidget(QLabel("실행 로그", objectName="logTitle"))
        toolbar.addWidget(QLabel("/workcell/events", objectName="logSource"))
        self.count = QLabel(objectName="caption")
        toolbar.addWidget(self.count)
        toolbar.addStretch()

        self.show_all = QPushButton("전체 회차")
        self.show_all.clicked.connect(lambda: self.select(None))
        self.pretty = QPushButton("JSON 정렬")
        self.pretty.setCheckable(True)
        self.pretty.toggled.connect(self.render)
        self.follow = QPushButton("자동 스크롤")
        self.follow.setCheckable(True)
        self.follow.setChecked(True)
        self.follow.toggled.connect(self.scroll_to_latest)
        self.expand = QPushButton("전체 화면")
        self.expand.setCheckable(True)
        for button in (self.show_all, self.pretty, self.follow, self.expand):
            button.setObjectName("logAction")
            button.setCursor(Qt.PointingHandCursor)
            toolbar.addWidget(button)

        self.output = QPlainTextEdit()
        self.output.setReadOnly(True)
        self.output.setPlaceholderText("이송 검증을 시작하면 실행 이벤트 원문이 표시됩니다.")
        self.output.setMinimumHeight(42)
        self.colors = EventColors(self.output.document())
        layout.addWidget(self.output, 1)
        self.select(None)

    def reset(self):
        # 다음 실행이 수락된 시점에만 표와 함께 비운다. 보기에 관한 설정은 유지한다.
        self.entries.clear()
        self.select(None)

    def receive(self, raw, data):
        # runner가 표준 출력에 쓰지 않는 주기적 상태 메시지는 로그에서도 제외한다.
        if data["event"] == "state":
            return
        number = data.get("number")
        self.entries.append((number, raw))
        if self.selected_number is None or number == self.selected_number:
            scrollbar = self.output.verticalScrollBar()
            previous = scrollbar.value()
            self.output.appendPlainText(self.format_entry(raw))
            if self.follow.isChecked():
                self.scroll_to_latest()
            else:
                scrollbar.setValue(previous)
            self.visible_count += 1
            self.update_count()

    def select(self, number):
        self.selected_number = number
        self.show_all.setEnabled(number is not None)
        self.render()

    def format_entry(self, raw):
        # 정렬은 표시할 때만 적용한다. 끄면 소수점과 공백까지 수신 당시 그대로 복원된다.
        if self.pretty.isChecked():
            return json.dumps(json.loads(raw), ensure_ascii=False, indent=2)
        return raw

    def render(self):
        visible = [self.format_entry(raw) for number, raw in self.entries
                   if self.selected_number is None or number == self.selected_number]
        self.output.setPlainText("\n".join(visible))
        self.visible_count = len(visible)
        self.update_count()
        self.scroll_to_latest()

    def update_count(self):
        scope = "전체" if self.selected_number is None else f"{self.selected_number}회차"
        self.count.setText(f"  {scope}  ·  {self.visible_count}건")

    def scroll_to_latest(self):
        if self.follow.isChecked():
            scrollbar = self.output.verticalScrollBar()
            scrollbar.setValue(scrollbar.maximum())
