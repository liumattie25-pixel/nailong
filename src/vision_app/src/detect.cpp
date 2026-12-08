#include<string>
std::string get_category(const std::string& label)
{
    if (label == "potato")
    return "厨余垃圾";
    if (label =="china" || label =="pebble" || label =="brick")
    return "其他垃圾";
    if (label =="paper cup1" || label =="paper cup2" || label =="paper cup3" || label == "bottle")
    return "可回收垃圾";
    else 
    return "未知";
}  