# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity (Gemini) | Hướng dẫn quy trình cài môi trường Windows (xử lý lỗi phiên bản Python 3.14 → chuyển sang 3.11), hỗ trợ cài đặt các hàm TODO ở CP1–CP5, kiểm tra lỗi định dạng bảng Markdown ở CP0 và tổng hợp số liệu từ `results/*.json` vào báo cáo | Không có lỗi làm fail test ở mã CP1–CP5; tuy nhiên ở lần chạy đầu trong môi trường tích hợp, công cụ chạy lệnh PowerShell gặp lỗi khởi tạo nên mình tự chạy toàn bộ lệnh `run.py check CP0–CP5`, `run.py all`, `evaluate.py` trên PowerShell thật để đối chiếu từng kết quả |

Tự kiểm chứng một kết quả và cách kiểm tra:
- Mình tự kiểm chứng lại phép ước lượng độ trễ thời gian $\tau = 139{,}75\text{ ms}$ bằng hai cách độc lập trong `results/cp5_time.json`: (1) cực tiểu hàm cost tái chiếu pixel trên S1–S3 cho $\tau = 139{,}75\text{ ms}$ (RMS đoạn S3 giảm từ 232,49 px xuống 1,17 px), và (2) dùng độ dịch vị trí cọc trong hệ thế giới $\{W\}$ ở hai tốc độ chạy thẳng S1 và S2 tại $\tau = 0$ để tính $\tau_{S1} = dx_{S1}/v_{S1} = 0{,}210 / 1{,}500 = 140{,}03\text{ ms}$ và $\tau_{S2} = dx_{S2}/v_{S2} = 0{,}106 / 0{,}751 = 141{,}26\text{ ms}$. Hai phương pháp khớp nhau trong vòng ~1,5 ms, đồng thời deskew đoạn S3 tại $\tau = 139{,}75\text{ ms}$ kéo RMS tường từ 14,0 cm xuống 1,67 cm. Ngoài ra, toàn bộ test `run.py check CP1–CP5` và `evaluate.py` đều chạy trực tiếp trên máy để xác nhận.

## Việc tốn nhiều thời gian nhất

Cài đặt môi trường ban đầu trên Windows (gặp lỗi build `contourpy` do máy mặc định dùng Python 3.14 không tương thích với `requirements.lock`, phải chuyển sang tạo `.venv` bằng Python 3.11) và kiểm tra kỹ quy ước dấu của hệ toạ độ `{C}` optical vs `{B}` body cùng công thức cập nhật ${}^B T_L$ ở CP3–CP4 để tránh đảo dấu $\theta, d$.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra đồng bộ đồng hồ và nguồn gắn timestamp giữa các cảm biến (PTP/hardware trigger, đảm bảo dùng thời điểm đo thật `t_meas` thay vì thời điểm driver nhận `t_recv`), sau đó chạy một vòng kiểm tra ngắn gồm đoạn đứng yên (nhìn vật ở nhiều khoảng cách gần–xa để kiểm extrinsics) và một đoạn quay tại chỗ (để đo $\tau$ và kiểm tra deskew) trước khi đưa robot vào vận hành.
