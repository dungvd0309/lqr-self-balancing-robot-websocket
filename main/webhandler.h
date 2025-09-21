extern String direction;
extern WebServer server;

//HTML cho trang web
const char htmlPage[] PROGMEM =
R"=====(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>ESP32 Controller</title>
    <style>
        body {
            display: flex;
            justify-content: center;
            font-family: Arial, sans-serif;
            height: 100vh;
            margin: 0;
            background-color: #f0f0f0;
        }
        h1 {
            text-align: center;
            color: #007BFF;
        }
        h2 {
            font-size: 28px;
            font-weight: bold;
            color: #000;
            position: absolute;
            top: 25%;
            left: 50%;
            transform: translate(-50%, -50%);
            text-align: center;
        }
        .controller {
            display: grid;
            grid-template-columns: repeat(3, 100px);
            grid-template-rows: repeat(3, 100px);
            position: absolute;
            bottom: 30px;
        }
        .button {
            background-color: #007BFF;
            color: white;
            font-size: 30px;
            border-radius: 20px;
            user-select: none;
        }
        .button:active {
            background-color: #0056b3;
        }
        .hidden {
            visibility: hidden;
        }
    </style>
</head>
<body>
    <h1>BỘ ĐIỀU KHIỂN<br>XE CÂN BẰNG ESP32</h1>
    <h2 id="angleDisplay">Góc nghiêng: nan°</h2>
    <div class="controller">
        <button class="button hidden"></button>
        <button class="button" 
                ontouchstart="sendCommand('up')" 
                ontouchend="sendCommand('stop')">&#8593;</button>
        <button class="button hidden"></button>
        <button class="button"  
                ontouchstart="sendCommand('left')" 
                ontouchend="sendCommand('stop')">&#8592;</button>
        <button class="button hidden"></button>
        <button class="button" 
                ontouchstart="sendCommand('right')" 
                ontouchend="sendCommand('stop')">&#8594;</button>
        <button class="button hidden"></button>
        <button class="button"
                ontouchstart="sendCommand('down')" 
                ontouchend="sendCommand('stop')">&#8595;</button>
        <button class="button hidden"></button>
    </div>

    <script>
        InitWebSocket()
        function InitWebSocket()
        {
            websock = new WebSocket('ws://'+window.location.hostname+':81/');
            websock.onmessage = function(evt)
            {
                JSONobj = JSON.parse(evt.data);
                angleDisplay.innerHTML = "Góc nghiêng: "+ parseFloat(JSONobj.angle).toFixed(1) +"°";
                if (Math.abs(JSONobj.angle) > 30) {
                    document.getElementById('angleDisplay').style.color = '#FF0000';
                } else {
                    document.getElementById('angleDisplay').style.color = '#000';
                }
            }
        }
        function sendCommand(direction)
        {
           data = "dir=" + direction;
           console.log(direction);
           websock.send(data);
        }
     </script>
</body>
</html>
)=====";

//Gửi HTML qua server
void webHandle()
{
  server.send(200,"text/html", htmlPage);
}

//Xử lý dữ liệu đầu vào
void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t welength)
{
  String payloadString = (const char *)payload; 

  if(type == WStype_TEXT) //nhận text từ client
  {
    byte separator = payloadString.indexOf('=');
    String var = payloadString.substring(0,separator);
    String val = payloadString.substring(separator+1);

    if(var == "dir")
    {
      direction = val;
      Serial.println(direction);
    }
  }
}