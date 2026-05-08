import tornado.websocket
import tornado.ioloop

async def websocket_client():
    url = "ws://localhost:8765/websocket"
    conn = await tornado.websocket.websocket_connect(url)
    
    print("Connected to server")
    response = await conn.read_message()
    print(f"Received: {response}")

    await conn.write_message("Hello from Client")
    response = await conn.read_message()
    print(f"Received: {response}")

    conn.close()

if __name__ == "__main__":
    tornado.ioloop.IOLoop.current().run_sync(websocket_client)
