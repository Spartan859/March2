from flask import Flask, render_template

# 创建一个 Flask 应用实例
app = Flask(__name__)

# 定义根路由 ("/") 的视图函数
# 当用户访问服务器的主页时，这个函数会被调用
@app.route('/')
def hello_world():
    return render_template('index.html')

# 定义另一个路由，例如 "/about"
@app.route('/about')
def about():
    return '<h3>关于页面</h3><p>这是一个简单的 Flask Web 应用示例。</p>'

# 确保这个脚本是直接被Python解释器执行，而不是被导入
if __name__ == '__main__':
    # 运行应用
    # host='0.0.0.0' 表示服务器会监听所有公共IP地址，
    # 这样您就可以从局域网内的其他设备访问它。
    # debug=True 会在代码更改后自动重启服务器，并提供有用的调试信息。
    app.run(host='0.0.0.0', port=5000, debug=True)


