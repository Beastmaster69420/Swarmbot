
        const ARENA_WIDTH = 555;
        const ARENA_HEIGHT = 850;
        const MIN_SAFE_VOLTAGE = 6.30;

        const canvas = document.getElementById("arena");
        const ctx = canvas.getContext("2d");

        const statusElement = document.getElementById("status");
        const botList = document.getElementById("botList");

        const disarmButton = document.getElementById("disarmButton");
        const commandStatus = document.getElementById("commandStatus");

        const startTestButton = document.getElementById("startTestButton");
        const stopTestButton = document.getElementById("stopTestButton");
        const motorStatus = document.getElementById("motorStatus");
        const motorDetails = document.getElementById("motorDetails");

        const botColors = {
            10: "#ef4444",
            11: "#2563eb",
            12: "#16a34a"
        };

        let bots = [];
        let obstacles = [];
        let goals = [];
        let motorTest = { active: false, status: "Idle" };

        function getBot(botId) {
            return bots.find(
                bot => Number(bot.bot_id) === Number(botId)
            );
        }

        function safetyDescription(bot) {
            if (!bot) return "No telemetry data";

            const age = Date.now() / 1000 -
                Number(bot.last_safety_telem || 0);

            const fresh = age >= 0 && age <= 1.0;

            return [
                `Armed: ${bot.armed === true ? "YES" :
                    bot.armed === false ? "NO" : "UNKNOWN"}`,
                `Cutoff: ${bot.low_voltage_cutoff === true ? "ACTIVE" :
                    bot.low_voltage_cutoff === false ? "NO" : "UNKNOWN"}`,
                `Safety telemetry: ${fresh ? "Fresh" : "STALE"}`,
                `Last command: ${bot.last_command || "UNKNOWN"}`
            ].join(" | ");
        }

        function setCommandStatus(message, color) {
            commandStatus.textContent = message;
            commandStatus.style.color = color || "#9ca3af";
        }

        function telemetryConfirmsDisarmed(botId) {
            const bot = getBot(botId);

            if (!bot || bot.armed !== false) {
                return false;
            }

            const age = Date.now() / 1000 -
                Number(bot.last_safety_telem || 0);

            return age >= 0 && age <= 1.0;
        }

        async function disarmAll() {
            if (!confirm("Send DISARM command to all three robots?")) {
                return;
            }

            disarmButton.disabled = true;

            setCommandStatus(
                "Stopping motor test and sending DISARM commands...",
                "#fbbf24"
            );

            try {
                const response = await fetch("/api/disarm-all", {
                    method: "POST"
                });

                if (!response.ok) {
                    throw new Error(`HTTP ${response.status}`);
                }

                const result = await response.json();

                const results = result.results || {};

                const allSent = [10, 11, 12].every(
                    id => results[String(id)] === true
                );

                const motorResult = result.motor_test || {};
                const motorStopError =
                    motorResult.status === "error";

                const sentBots = [10, 11, 12].filter(
                    id => results[String(id)] === true
                );

                const failedBots = [10, 11, 12].filter(
                    id => results[String(id)] !== true
                );

                if (allSent && !motorStopError) {
                    setCommandStatus(
                        "DISARM packets sent to all three robots. " +
                        "Waiting for fresh telemetry to confirm disarmed state.",
                        "#22c55e"
                    );
                } else {
                    let message =
                        `DISARM sent to Bots: ${sentBots.join(", ") || "None"}.`;

                    if (failedBots.length > 0) {
                        message +=
                            ` Transmission failed for Bots: ${failedBots.join(", ")}.`;
                    }

                    if (motorStopError) {
                        message +=
                            ` Motor-test stop error: ${motorResult.message || "Check server logs"}.`;
                    }

                    setCommandStatus(message, "#ef4444");
                }

            } catch (error) {
                setCommandStatus(
                    "DISARM request failed: " + error.message,
                    "#ef4444"
                );
            } finally {
                disarmButton.disabled = false;
            }
        }

        function validateMotorInputs() {
            const botId = Number(
                document.getElementById("testBot").value
            );

            const pwmLeft = Number(
                document.getElementById("pwmLeft").value
            );

            const pwmRight = Number(
                document.getElementById("pwmRight").value
            );

            const duration = Number(
                document.getElementById("testDuration").value
            );

            if (![10, 11, 12].includes(botId)) {
                throw new Error("Select a valid robot.");
            }

            if (!Number.isInteger(pwmLeft) || Math.abs(pwmLeft) > 80) {
                throw new Error(
                    "Left PWM must be an integer between -80 and 80."
                );
            }

            if (!Number.isInteger(pwmRight) || Math.abs(pwmRight) > 80) {
                throw new Error(
                    "Right PWM must be an integer between -80 and 80."
                );
            }

            if (!Number.isInteger(duration) ||
                duration < 100 || duration > 2000) {
                throw new Error(
                    "Duration must be between 100 and 2000 ms."
                );
            }

            const bot = getBot(botId);

            if (!bot) {
                throw new Error(
                    "No telemetry data for selected robot."
                );
            }

            const age = Date.now() / 1000 -
                Number(bot.last_safety_telem || 0);

            if (age < 0 || age > 1.0) {
                throw new Error(
                    "Selected robot safety telemetry is stale."
                );
            }

            if (bot.armed !== false) {
                throw new Error(
                    "Robot must be confirmed disarmed before starting."
                );
            }

            if (bot.low_voltage_cutoff !== false) {
                throw new Error(
                    "Battery cutoff is active or status is unknown."
                );
            }

            const voltage = Number(bot.voltage);

            if (!Number.isFinite(voltage) ||
                voltage <= MIN_SAFE_VOLTAGE) {
                throw new Error(
                    `Battery voltage must be above ${MIN_SAFE_VOLTAGE.toFixed(2)} V.`
                );
            }

            return {
                bot_id: botId,
                pwm_left: pwmLeft,
                pwm_right: pwmRight,
                duration_ms: duration,
                constant_speed_mode:
                    document.getElementById("constantSpeedMode").checked
            };
        }

        async function startMotorTest() {
            if (motorTest.active) {
                motorStatus.textContent =
                    "A motor test is already active.";
                return;
            }

            startTestButton.disabled = true;
            motorStatus.textContent = "Validating...";

            try {
                const payload = validateMotorInputs();

                if (!confirm(
                    `Start Bot ${payload.bot_id} motor test?\n` +
                    `Left PWM: ${payload.pwm_left}\n` +
                    `Right PWM: ${payload.pwm_right}\n` +
                    `Duration: ${payload.duration_ms} ms\n\n` +
                    "Confirm the robot is secured with wheels off the ground."
                )) {
                    return;
                }

                motorStatus.textContent = "Starting test...";

                const response = await fetch("/api/motor-test/start", {
                    method: "POST",
                    headers: {
                        "Content-Type": "application/json"
                    },
                    body: JSON.stringify(payload)
                });

                const result = await response.json();

                if (!response.ok) {
                    throw new Error(
                        result.detail || `HTTP ${response.status}`
                    );
                }

                motorStatus.textContent =
                    "Test accepted. Waiting for robot telemetry.";

                motorDetails.textContent =
                    `Bot ${result.bot_id} | ` +
                    `Left: ${result.pwm_left} | ` +
                    `Right: ${result.pwm_right} | ` +
                    `Duration: ${result.duration_ms} ms`;

            } catch (error) {
                motorStatus.textContent =
                    "Start failed: " + error.message;

                motorDetails.textContent = "";
            } finally {
                startTestButton.disabled = Boolean(motorTest.active);
            }
        }

        async function stopMotorTest() {
            stopTestButton.disabled = true;

            motorStatus.textContent = "Sending STOP command...";

            try {
                const response = await fetch("/api/motor-test/stop", {
                    method: "POST"
                });

                const result = await response.json();

                if (!response.ok) {
                    throw new Error(
                        result.detail || `HTTP ${response.status}`
                    );
                }

                if (result.status === "error") {
                    throw new Error(
                        result.message || "Motor-test stop failed."
                    );
                }

                if (result.status === "idle") {
                    motorStatus.textContent =
                        "No active motor test.";
                } else {
                    motorStatus.textContent =
                        "STOP command transmitted. " +
                        "Check fresh telemetry for disarmed confirmation.";
                }

                if (result.bot_id) {
                    motorDetails.textContent =
                        telemetryConfirmsDisarmed(result.bot_id)
                            ? `Bot ${result.bot_id}: Disarmed confirmed by fresh telemetry.`
                            : `Bot ${result.bot_id}: Waiting for fresh disarmed telemetry.`;
                }

            } catch (error) {
                motorStatus.textContent =
                    "STOP request error: " + error.message;
            } finally {
                stopTestButton.disabled = !motorTest.active;
            }
        }

        function updateMotorTest(data) {
            if (!data) return;

            motorTest = data;

            motorStatus.textContent =
                data.status || "Unknown";

            if (data.active) {
                motorDetails.textContent =
                    `Bot ${data.bot_id} | ` +
                    `Left: ${data.pwm_left} | ` +
                    `Right: ${data.pwm_right} | ` +
                    `Duration: ${data.duration_ms} ms`;
            } else {
                motorDetails.textContent = data.error
                    ? `Error: ${data.error}`
                    : "No active motor test.";
            }

            startTestButton.disabled = Boolean(data.active);
            stopTestButton.disabled = !data.active;
        }

        function drawGrid() {
            ctx.clearRect(
                0, 0,
                canvas.width,
                canvas.height
            );

            ctx.fillStyle = "#f8fafc";

            ctx.fillRect(
                0, 0,
                canvas.width,
                canvas.height
            );

            ctx.strokeStyle = "#dbe2ea";
            ctx.lineWidth = 1;

            for (let x = 0; x <= ARENA_WIDTH; x += 50) {
                ctx.beginPath();
                ctx.moveTo(x, 0);
                ctx.lineTo(x, ARENA_HEIGHT);
                ctx.stroke();
            }

            for (let y = 0; y <= ARENA_HEIGHT; y += 50) {
                ctx.beginPath();
                ctx.moveTo(0, y);
                ctx.lineTo(ARENA_WIDTH, y);
                ctx.stroke();
            }

            ctx.strokeStyle = "#111827";
            ctx.lineWidth = 3;

            ctx.strokeRect(
                0, 0,
                ARENA_WIDTH,
                ARENA_HEIGHT
            );
        }

        function drawObstacle(obstacle) {
            const x = Number(obstacle.x);
            const y = Number(obstacle.y);

            if (!Number.isFinite(x) ||
                !Number.isFinite(y)) return;

            ctx.beginPath();
            ctx.arc(x, y, 13, 0, Math.PI * 2);

            ctx.fillStyle = "#f97316";
            ctx.fill();

            ctx.strokeStyle = "#9a3412";
            ctx.lineWidth = 2;
            ctx.stroke();

            ctx.fillStyle = "#111827";
            ctx.font = "bold 11px Arial";
            ctx.textAlign = "center";

            ctx.fillText(
                `O${obstacle.id}`,
                x,
                y + 25
            );
        }

        function drawGoal(goal) {
            const x = Number(goal.x);
            const y = Number(goal.y);

            if (!Number.isFinite(x) ||
                !Number.isFinite(y)) return;

            ctx.save();

            ctx.translate(x, y);
            ctx.rotate(Math.PI / 4);

            ctx.fillStyle = "#a855f7";
            ctx.fillRect(-9, -9, 18, 18);

            ctx.strokeStyle = "#581c87";
            ctx.lineWidth = 2;
            ctx.strokeRect(-9, -9, 18, 18);

            ctx.restore();

            ctx.fillStyle = "#111827";
            ctx.font = "bold 11px Arial";
            ctx.textAlign = "center";

            ctx.fillText(
                `G${goal.id}`,
                x,
                y + 25
            );
        }

        function drawRobot(bot) {
            if (!bot.visible) return;

            const x = Number(bot.x);
            const y = Number(bot.y);
            const theta = Number(bot.theta);

            if (!Number.isFinite(x) ||
                !Number.isFinite(y) ||
                !Number.isFinite(theta)) return;

            if (x < 0 || x > ARENA_WIDTH ||
                y < 0 || y > ARENA_HEIGHT) return;

            const color =
                botColors[bot.bot_id] || "#7c3aed";

            ctx.save();

            ctx.translate(x, y);
            ctx.rotate(theta);

            ctx.beginPath();

            ctx.moveTo(19, 0);
            ctx.lineTo(-11, -11);
            ctx.lineTo(-7, 0);
            ctx.lineTo(-11, 11);

            ctx.closePath();

            ctx.fillStyle = color;
            ctx.fill();

            ctx.strokeStyle = "#111827";
            ctx.lineWidth = 1.5;
            ctx.stroke();

            ctx.restore();

            ctx.fillStyle = "#111827";
            ctx.font = "bold 13px Arial";
            ctx.textAlign = "center";

            ctx.fillText(
                `Bot ${bot.bot_id}`,
                x,
                y + 25
            );
        }

        function drawArena() {
            drawGrid();

            for (const obstacle of obstacles) {
                drawObstacle(obstacle);
            }

            for (const goal of goals) {
                drawGoal(goal);
            }

            for (const bot of bots) {
                drawRobot(bot);
            }
        }

        function updateBotList() {
            botList.innerHTML = "";

            for (const bot of bots) {
                const item = document.createElement("div");
                item.className = "bot";

                const visible = Boolean(bot.visible);
                const voltage = Number(bot.voltage);

                const batteryText = Number.isFinite(voltage)
                    ? `${voltage.toFixed(2)} V`
                    : "No data";

                const telemetryOnline =
                    Number(bot.last_telem) > 0 &&
                    (Date.now() / 1000 -
                        Number(bot.last_telem)) < 15;

                const telemetryColor =
                    telemetryOnline ? "#22c55e" : "#ef4444";

                const armedText =
                    bot.armed === true ? "ARMED" :
                        bot.armed === false ? "DISARMED" :
                            "UNKNOWN";

                const cutoffText =
                    bot.low_voltage_cutoff === true ? "ACTIVE" :
                        bot.low_voltage_cutoff === false ? "NO" :
                            "UNKNOWN";

                const safetyAge =
                    Date.now() / 1000 -
                    Number(bot.last_safety_telem || 0);

                const safetyFresh =
                    safetyAge >= 0 && safetyAge <= 1.0;

                const confirmedDisarmed =
                    safetyFresh && bot.armed === false;

                item.innerHTML = `
                    <strong>Bot ${bot.bot_id}</strong>

                    <span style="color:${visible ? "#22c55e" : "#ef4444"}">
                        ${visible ? "Visible" : "Lost"}
                    </span>

                    <br>
                    X: ${Number(bot.x).toFixed(1)} mm |
                    Y: ${Number(bot.y).toFixed(1)} mm

                    <br>
                    Heading: ${Number(bot.theta).toFixed(2)} rad

                    <br>
                    Battery: ${batteryText}

                    <br>
                    IP: ${bot.ip || "Unknown"}

                    <br>
                    Telemetry:
                    <span style="color:${telemetryColor}">
                        ${telemetryOnline ? "Online" : "Offline"}
                    </span>

                    <br>
                    Motor state: ${armedText}

                    <br>
                    Low-voltage cutoff: ${cutoffText}

                    <br>
                    Safety telemetry:
                    <span style="color:${safetyFresh ? "#22c55e" : "#ef4444"}">
                        ${safetyFresh ? "Fresh" : "STALE"}
                    </span>

                    <br>
                    Disarm confirmation:
                    <span style="color:${confirmedDisarmed ? "#22c55e" : "#f59e0b"}">
                        ${confirmedDisarmed ? "Confirmed" : "Not confirmed"}
                    </span>

                    <br>
                    Last command: ${bot.last_command || "UNKNOWN"}
                `;

                botList.appendChild(item);
            }
        }

        function connectWebSocket() {
            const protocol =
                location.protocol === "https:" ? "wss:" : "ws:";

            const socket = new WebSocket(
                `${protocol}//${location.host}/ws`
            );

            socket.onopen = () => {
                statusElement.textContent = "Connected";
                statusElement.style.color = "#22c55e";
            };

            socket.onmessage = (event) => {
                try {
                    const data = JSON.parse(event.data);

                    if (data.type === "state") {
                        bots = data.bots || [];
                        obstacles = data.obstacles || [];
                        goals = data.goals || [];

                        drawArena();
                        updateBotList();
                        updateMotorTest(data.motor_test);

                        if (data.status) {
                            statusElement.textContent = data.status;
                        }

                        const selectedBotId =
                            Number(document.getElementById("testBot").value);

                        if (telemetryConfirmsDisarmed(selectedBotId) &&
                            commandStatus.textContent.includes("Waiting for fresh telemetry")) {
                            setCommandStatus(
                                `Bot ${selectedBotId} disarmed state confirmed by fresh telemetry.`,
                                "#22c55e"
                            );
                        }
                    }

                } catch (error) {
                    console.error(
                        "Invalid dashboard data:",
                        error
                    );
                }
            };

            socket.onclose = () => {
                statusElement.textContent =
                    "Disconnected - reconnecting...";

                statusElement.style.color = "#f59e0b";

                setTimeout(connectWebSocket, 1500);
            };

            socket.onerror = () => socket.close();
        }

        drawArena();
        connectWebSocket();
    