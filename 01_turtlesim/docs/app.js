import { startControls } from "./controls.js";

// 제어 노드와 동일한 설정으로 입력 범위와 기본값을 구성한다.
try {
  const response = await fetch("scenarios.json");
  if (!response.ok) throw new Error("실행 조건을 읽지 못했습니다.");
  startControls(await response.json());
} catch (error) {
  document.getElementById("connection").textContent = "초기화 실패";
  document.getElementById("message").textContent = error.message;
}
