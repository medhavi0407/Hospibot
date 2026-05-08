import tornado.web
import tornado.websocket
import tornado.ioloop

class WebSocketHandler(tornado.websocket.WebSocketHandler):
    def open(self):
        print("Client connected")
        self.write_message("Hello from Tornado WebSocket Server!")

    def on_message(self, message):
        print(f"Received from client: {message}")
        self.write_message(f"Server received: {message}")

    def on_close(self):
        print("Client disconnected")

def make_app():
    return tornado.web.Application([(r"/websocket", WebSocketHandler)])

if __name__ == "__main__":
    app = make_app()
    app.listen(8765)  # Listen on port 8765
    print("WebSocket Server running on ws://localhost:8765/websocket")
    tornado.ioloop.IOLoop.current().start()
