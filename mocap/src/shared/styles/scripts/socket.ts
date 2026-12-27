import { io } from 'socket.io-client';

// polling only: the Werkzeug dev server cannot upgrade to websocket (500 + ConnectionError traceback)
export const socket = io(`http://${window.location.hostname}:3001`, { transports: ["polling"] });
