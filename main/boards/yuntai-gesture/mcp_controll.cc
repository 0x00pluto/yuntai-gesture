#include <cJSON.h>
#include <esp_log.h>
#include <cstring>
#include <string>

#include "application.h"
#include "board.h"
#include "mcp_server.h"

#include "mcp_controll.h"
#include "assets/lang_config.h"//跟语言包有关
#include "display.h"//跟显示有关

#include "dht11_controll.h"

#define TAG "MCPController"
// 前置声明
class MCPController;
static MCPController* g_MCPController = nullptr;

static std::string JsonEscape(const std::string& text)
{
    std::string result;
    result.reserve(text.length());

    for (char ch : text) {
        switch (ch) {
        case '\\':
            result += "\\\\";
            break;
        case '"':
            result += "\\\"";
            break;
        case '\n':
            result += "\\n";
            break;
        case '\r':
            result += "\\r";
            break;
        case '\t':
            result += "\\t";
            break;
        default:
            result += ch;
            break;
        }
    }

    return result;
}

static std::string MakeDht11JsonResult(bool success,
                                       const std::string& message,
                                       float temperature = 0.0f,
                                       float humidity = 0.0f)
{
    std::ostringstream response;

    response << "{\"success\": " << (success ? "true" : "false")
             << ", \"message\": \"" << JsonEscape(message) << "\"";

    if (success) {
        response << std::fixed << std::setprecision(1)
                 << ", \"temperature\": " << temperature
                 << ", \"temperature_unit\": \"celsius\""
                 << ", \"humidity\": " << humidity
                 << ", \"humidity_unit\": \"percent\""
                 << ", \"temperature_range\": \"0-50 celsius\""
                 << ", \"humidity_range\": \"20-95 percent\""
                 << ", \"temperature_error\": \"+-2 celsius\""
                 << ", \"humidity_error\": \"+-5 percent\"";
    }

    response << "}";
    return response.str();
}

class MCPController {
private:
public:
    MCPController() {
        // 先设置全局指针
        g_MCPController = this;

        ESP_LOGI(TAG, "MCP控制器初始化完成");
        dht11_controll_init();
        
        RegisterMcpTools();
    }

    void RegisterMcpTools() {
    auto& mcp_server = McpServer::GetInstance();
    
    ESP_LOGI(TAG, "开始注册MCP工具...");

    mcp_server.AddTool("self.reminder.set_reminder",
        "Set a reminder with flexible time specification and auto wake-up functionality.\n"
        "Args:\n"
        "  `content`: The reminder content/message.\n"
        "  `time_spec`: Time specification in one of these formats:\n"
        "    - 'X seconds' or 'X秒' (e.g., '30 seconds', '30秒')\n"
        "    - 'X minutes' or 'X分钟' (e.g., '30 minutes', '30分钟')\n"
        "    - 'X hours' or 'X小时' (e.g., '2 hours', '2小时')\n"
        "    - 'HH:MM' for specific time today (e.g., '14:30')\n"
        "    - 'YYYY-MM-DD HH:MM' for specific date and time (e.g., '2024-12-25 09:00')\n"
        "    - If not specified, defaults to 10 minutes from now\n"
        "  `repeat`: Whether the reminder should repeat (default: false).\n"
        "Return:\n"
        "  A JSON object indicating success or failure.",
        PropertyList({
            Property("content", kPropertyTypeString),
            Property("time_spec", kPropertyTypeString, "10 minutes"),
            Property("repeat", kPropertyTypeBoolean, false)
        }),
        [](const PropertyList& properties) -> ReturnValue {
            std::string content = properties["content"].value<std::string>();
            std::string time_spec = properties["time_spec"].value<std::string>();
            bool repeat = properties["repeat"].value<bool>();
            
            // Parse time specification
            uint64_t delay_us = 0;
            std::string parsed_time_info;
            
            // Helper function to parse time specification
            auto parse_time_spec = [&](const std::string& spec) -> bool {
                // Remove leading/trailing whitespace
                std::string trimmed = spec;
                trimmed.erase(0, trimmed.find_first_not_of(" \t"));
                trimmed.erase(trimmed.find_last_not_of(" \t") + 1);
                
                // Check for seconds format
                if (trimmed.find("seconds") != std::string::npos || trimmed.find("秒") != std::string::npos) {
                    int seconds = 0;
                    if (sscanf(trimmed.c_str(), "%d", &seconds) == 1 && seconds > 0 && seconds <= 86400) {
                        delay_us = static_cast<uint64_t>(seconds) * 1000000;
                        parsed_time_info = std::to_string(seconds) + " seconds from now";
                        return true;
                    }
                }
                
                // Check for minutes format
                if (trimmed.find("minutes") != std::string::npos || trimmed.find("分钟") != std::string::npos) {
                    int minutes = 0;
                    if (sscanf(trimmed.c_str(), "%d", &minutes) == 1 && minutes > 0 && minutes <= 1440) {
                        delay_us = static_cast<uint64_t>(minutes) * 60 * 1000000;
                        parsed_time_info = std::to_string(minutes) + " minutes from now";
                        return true;
                    }
                }
                
                // Check for hours format
                if (trimmed.find("hours") != std::string::npos || trimmed.find("小时") != std::string::npos) {
                    int hours = 0;
                    if (sscanf(trimmed.c_str(), "%d", &hours) == 1 && hours > 0 && hours <= 24) {
                        delay_us = static_cast<uint64_t>(hours) * 60 * 60 * 1000000;
                        parsed_time_info = std::to_string(hours) + " hours from now";
                        return true;
                    }
                }
                
                // Check for HH:MM format (today)
                int hour, minute;
                if (sscanf(trimmed.c_str(), "%d:%d", &hour, &minute) == 2 && 
                    hour >= 0 && hour <= 23 && minute >= 0 && minute <= 59) {
                    
                    time_t now = time(NULL);
                    struct tm* tm_now = localtime(&now);
                    
                    // Check if system time is set
                    if (tm_now->tm_year < 2025 - 1900) {
                        ESP_LOGW(TAG, "System time not set, cannot use absolute time");
                        return false;
                    }
                    
                    struct tm target_tm = *tm_now;
                    target_tm.tm_hour = hour;
                    target_tm.tm_min = minute;
                    target_tm.tm_sec = 0;
                    
                    time_t target_time = mktime(&target_tm);
                    
                    // If the time has already passed today, set for tomorrow
                    if (target_time <= now) {
                        target_tm.tm_mday += 1;
                        target_time = mktime(&target_tm);
                    }
                    
                    int64_t diff_seconds = target_time - now;
                    if (diff_seconds > 0) {
                        delay_us = static_cast<uint64_t>(diff_seconds) * 1000000;
                        char time_str[32];
                        strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M", &target_tm);
                        parsed_time_info = std::string("at ") + time_str;
                        return true;
                    }
                }
                
                // Check for YYYY-MM-DD HH:MM format
                int year, month, day;
                if (sscanf(trimmed.c_str(), "%d-%d-%d %d:%d", &year, &month, &day, &hour, &minute) == 5 &&
                    year >= 2024 && year <= 2030 && month >= 1 && month <= 12 && 
                    day >= 1 && day <= 31 && hour >= 0 && hour <= 23 && minute >= 0 && minute <= 59) {
                    
                    time_t now = time(NULL);
                    struct tm* tm_now = localtime(&now);
                    
                    // Check if system time is set
                    if (tm_now->tm_year < 2025 - 1900) {
                        ESP_LOGW(TAG, "System time not set, cannot use absolute time");
                        return false;
                    }
                    
                    struct tm target_tm = {};
                    target_tm.tm_year = year - 1900;
                    target_tm.tm_mon = month - 1;
                    target_tm.tm_mday = day;
                    target_tm.tm_hour = hour;
                    target_tm.tm_min = minute;
                    target_tm.tm_sec = 0;
                    target_tm.tm_isdst = -1;
                    
                    time_t target_time = mktime(&target_tm);
                    
                    if (target_time > now) {
                        int64_t diff_seconds = target_time - now;
                        delay_us = static_cast<uint64_t>(diff_seconds) * 1000000;
                        parsed_time_info = trimmed;
                        return true;
                    }
                }
                
                return false;
            };
            
            if (!parse_time_spec(time_spec)) {
                ESP_LOGE(TAG, "Invalid time specification: %s", time_spec.c_str());
                return "{\"success\": false, \"message\": \"Invalid time specification. Use formats like '30 seconds', '30 minutes', '2 hours', '14:30', or '2024-12-25 09:00'\"}";
            }
            
            ESP_LOGI(TAG, "Setting reminder: '%s' %s, repeat: %s", content.c_str(), parsed_time_info.c_str(), repeat ? "true" : "false");
            
            // Define reminder data structure
            struct ReminderData {
                std::string content;
                bool repeat;
                uint64_t repeat_interval_us;
                esp_timer_handle_t timer_handle;
            };
            
            // Allocate reminder data (will be freed in timer callback)
            ReminderData* reminder_data = new ReminderData{content, repeat, delay_us, nullptr};
            
            // Create timer configuration
            esp_timer_create_args_t timer_args = {
                .callback = [](void* arg) {
                    ReminderData* data = static_cast<ReminderData*>(arg);
                    
                    // Log reminder trigger
                    ESP_LOGI(TAG, "=== REMINDER TRIGGERED ===");
                    ESP_LOGI(TAG, "Reminder content: %s", data->content.c_str());
                    
                    // 使用Schedule将显示和语音播报移到主任务中执行，避免在
                    // esp_timer 回调线程中直接访问 LVGL/Display。
                    std::string content_copy = data->content;
                    ESP_LOGI(TAG, "Scheduling reminder notification...");
                    Application::GetInstance().Schedule([content_copy]() {                        
                        ESP_LOGI(TAG, "Showing reminder alert and content...");
                        Application::GetInstance().Alert("提醒", content_copy.c_str(), "neutral");
                        auto& board = Board::GetInstance();
                        auto display = board.GetDisplay();
                        if (display) {
                            display->ShowNotification(content_copy);
                        }
                        
                        ESP_LOGI(TAG, "Sending reminder content...");
                        std::string reminder_content = "[YYDS]" + content_copy;
                        ESP_LOGI(TAG, "Reminder event payload: %s", reminder_content.c_str());
                        zyk_notify(reminder_content);
                        ESP_LOGI(TAG, "Reminder process completed");
                    });
                    
                    ESP_LOGI(TAG, "=== REMINDER CALLBACK SCHEDULED ===");
                    
                    // If not repeating, clean up
                    if (!data->repeat) {
                        esp_timer_delete(data->timer_handle);
                        delete data;
                    }
                },
                .arg = reminder_data,
                .dispatch_method = ESP_TIMER_TASK,
                .name = "reminder_timer",
                .skip_unhandled_events = false
            };
            
            // Create and start timer
            esp_err_t err = esp_timer_create(&timer_args, &reminder_data->timer_handle);
            if (err != ESP_OK) {
                delete reminder_data;
                ESP_LOGE(TAG, "Failed to create reminder timer: %s", esp_err_to_name(err));
                return "{\"success\": false, \"message\": \"Failed to create reminder timer\"}";
            }
            
            if (repeat) {
                err = esp_timer_start_periodic(reminder_data->timer_handle, delay_us);
            } else {
                err = esp_timer_start_once(reminder_data->timer_handle, delay_us);
            }
            
            if (err != ESP_OK) {
                esp_timer_delete(reminder_data->timer_handle);
                delete reminder_data;
                ESP_LOGE(TAG, "Failed to start reminder timer: %s", esp_err_to_name(err));
                return "{\"success\": false, \"message\": \"Failed to start reminder timer\"}";
            }
            
            // Create JSON response
            std::string response = "{\"success\": true, \"message\": \"Reminder set successfully\", ";
            response += "\"content\": \"" + content + "\", ";
            response += "\"time_spec\": \"" + time_spec + "\", ";
            response += "\"parsed_time\": \"" + parsed_time_info + "\", ";
            response += "\"repeat\": " + std::string(repeat ? "true" : "false") + "}";
            
            return response;
        });

    mcp_server.AddTool("system.event.notify",
    "Acknowledge and respond to system event notifications.\n"
    "When you receive a message starting with [YYDS], you should call this tool first,\n"
    "then generate a friendly voice response to notify the user.\n"
    "\n"
    "WORKFLOW:\n"
    "  1. Receive message like '[YYDS]吃药'\n"
    "  2. Call this tool with the appropriate event_type and content\n"
    "  3. Generate a creative, fun, and friendly voice response (DO NOT call set_reminder again!)\n"
    "\n"
    "Args:\n"
    "  `event_type`: Event type from the received message:\n"
    "\n"
    "    - 'YYDS': Reminder triggered (content is dynamic)\n"
    "      * You received: '[YYDS]吃药' → event_type='YYDS', content='吃药'\n"
    "      * Meaning: Reminder time has arrived, user should do this NOW\n"
    "      * Be creative! Some response ideas:\n"
    "        - \"叮咚~吃药时间到！来,张嘴,啊~\"\n"
    "        - \"主人主人！药药不能忘,健康第一位！\"\n"
    "        - \"时间到！该吃药啦,我可是准时的小闹钟哦~\"\n"
    "        - \"嘿！别忘了吃药,身体棒棒才能继续玩耍呀！\"\n"
    "      * CRITICAL: DO NOT call set_reminder! Just notify user it's time.\n"
    "\n"
    "  `content`: The content extracted from [YYDS] messages\n"
    "\n"
    "RESPONSE STYLE GUIDE:\n"
    "  - Be playful and creative! Don't use the same response every time\n"
    "  - Use emojis in your thinking, but natural speech in responses\n"
    "  - Add personality: use 语气词 like ~, 呀, 哦, 呢, 啦\n"
    "  - Vary your tone: sometimes cheerful, sometimes caring, sometimes funny\n"
    "  - Keep it concise but memorable (1-2 sentences)\n"
    "  - Make the user smile! 😊\n"
    "\n"
    "IMPORTANT DISTINCTIONS:\n"
    "  - User says: \"30秒后提醒我吃药\" → Call set_reminder (setting a future reminder)\n"
    "  - System sends: \"[YYDS]吃药\" → Call system.event.notify then respond (reminder triggered)\n"
    "\n"
    "Return:\n"
    "  A JSON object indicating the event was acknowledged.",
    PropertyList({
        Property("event_type", kPropertyTypeString),
        Property("content", kPropertyTypeString, "")
    }),
    [](const PropertyList& properties) -> ReturnValue {
        std::string event_type = properties["event_type"].value<std::string>();
        std::string content = properties["content"].value<std::string>();
        
        ESP_LOGI(TAG, "System event acknowledged by LLM: type=%s, content=%s", 
                event_type.c_str(), content.c_str());
        
        // 验证事件类型
        if (event_type == "YYDS") {
            ESP_LOGI(TAG, "Reminder event acknowledged: %s", content.c_str());
        } 
        else {
            ESP_LOGE(TAG, "Unknown event type: %s", event_type.c_str());
            return "{\"success\": false, \"message\": \"Unknown event type\"}";
        }
        
        // 工具只是用于确认,实际的通知已经由 zyk_notify 发送
        // 这里可以记录日志、更新状态等
        
        std::string response = "{\"success\": true, \"message\": \"Event acknowledged\", ";
        response += "\"event_type\": \"" + event_type + "\", ";
        response += "\"content\": \"" + content + "\"}";
        
        return response;
    });

    /* 获取温湿度 */
        mcp_server.AddTool("self.sensor.get_temperature_humidity",
            "Read current temperature and humidity from the DHT11 sensor.\n"
            "Use this tool when the user wants to know the current room temperature, humidity, or indoor environment status.\n"
            "\n"
            "Sensor:\n"
            "  DHT11 connected to GPIO18.\n"
            "\n"
            "Measurement range:\n"
            "  Humidity: 20% to 95%, typical error +-5%.\n"
            "  Temperature: 0 to 50 Celsius, typical error +-2 Celsius.\n"
            "\n"
            "Args:\n"
            "  None\n"
            "\n"
            "Return:\n"
            "  A JSON object containing success, temperature, humidity, units, range and typical error.",
            PropertyList(std::vector<Property>{}),
            [](const PropertyList& properties) -> ReturnValue {
                float temperature = 0.0f;
                float humidity = 0.0f;

                esp_err_t ret = dht11_controll_get_value(&temperature, &humidity);
                if (ret == ESP_OK) {
                    ESP_LOGI(TAG,
                             "DHT11 read ok, temperature=%.1fC, humidity=%.1f%%",
                             temperature,
                             humidity);
                    return MakeDht11JsonResult(true,
                                               "temperature and humidity read successfully",
                                               temperature,
                                               humidity);
                }

                ESP_LOGE(TAG, "DHT11 read failed: %s", esp_err_to_name(ret));
                return MakeDht11JsonResult(false, "failed to read temperature and humidity");
            });

}

    ~MCPController() {
        ESP_LOGI(TAG, "MCP控制器析构");
    }
};

void Initialize_zyk() {
    if (g_MCPController == nullptr) {
        g_MCPController = new MCPController();
        ESP_LOGI(TAG, "初始化并注册MCP工具");
    }
}

void zyk_notify(const std::string& system_message) {
    auto& app = Application::GetInstance();
    const auto state = app.GetDeviceState();
    ESP_LOGI(TAG, "Preparing system event: %s (state=%d)", system_message.c_str(), (int)state);

    if (state == kDeviceStateListening) {
        auto protocol = app.GetProtocol();
        if (protocol) {
            ESP_LOGI(TAG, "Sending system event now: %s", system_message.c_str());
            protocol->SendWakeWordDetected(system_message);
            ESP_LOGI(TAG, "System event sent via protocol (listening)");
        } else {
            ESP_LOGW(TAG, "Protocol not available to send system event");
        }
        return;
    }

    if (state == kDeviceStateIdle) {
        // 空闲态可能还没有音频通道，交给 Application 负责建立连接，
        // 并在通道就绪后发送 [YYDS]。
        ESP_LOGI(TAG, "Device is idle; invoking wake word flow for system event");
        app.WakeWordInvoke(system_message);
        return;
    }

    // speaking 等状态沿用已验证正常的中断对话流程。
    ESP_LOGI(TAG, "Device is busy; toggling chat before sending system event");
    app.ToggleChatState();
    app.Schedule([&app, system_message]() {
        vTaskDelay(pdMS_TO_TICKS(150));
        auto protocol = app.GetProtocol();
        if (protocol) {
            ESP_LOGI(TAG, "Sending system event after chat toggle: %s", system_message.c_str());
            protocol->SendWakeWordDetected(system_message);
            ESP_LOGI(TAG, "System event sent via protocol (idle)");
        } else {
            ESP_LOGW(TAG, "Protocol not available to send system event");
        }
    });
}
